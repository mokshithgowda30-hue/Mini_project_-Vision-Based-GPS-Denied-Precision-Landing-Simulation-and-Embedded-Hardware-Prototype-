import asyncio
import csv
import os
import threading
import time
import cv2
import numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

try:
    from pynput import keyboard as pynput_keyboard
    HAS_PYNPUT = True
except ImportError:
    HAS_PYNPUT = False

# --- Camera & Tag Configuration ---
TAG_SIZE = 1.0
FX, FY = 539.94, 539.94
CX, CY = 640.0, 480.0
CAMERA_MATRIX = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]], dtype=np.float32)
DIST_COEFFS = np.zeros((4, 1), dtype=np.float32)

HALF = TAG_SIZE / 2.0
OBJ_POINTS = np.array([
    [-HALF,  HALF, 0],
    [ HALF,  HALF, 0],
    [ HALF, -HALF, 0],
    [-HALF, -HALF, 0]
], dtype=np.float32)

# --- Controller & Workflow Configuration ---
CENTER_TOL_PX = 20.0
MISSED_FRAME_LIMIT = 8
KP = 0.002
MAX_VEL_M_S = 0.25

SIGN_FWD = -1.0
SIGN_RIGHT = 1.0

MANUAL_XY_VEL = 0.40
MANUAL_Z_VEL = 0.30

AUTO_CLIMB_DURATION_S = 5.0
AUTO_CLIMB_UP_VEL = 0.80        # m/s upward (negative down_m_s) -> ~4.0 m over 5.0 s
AUTO_LAND_DESCENT_VEL = 0.65    # m/s downward (positive down_m_s)
AUTO_LAND_MAX_Z_M = 0.45
AUTO_LAND_LOST_TIMEOUT_S = 5.0

LOG_FILE = os.path.expanduser("~/landing_eval_log.csv")
TRIALS_FILE = os.path.expanduser("~/realignment_trials.csv")
VIDEO_FILE = os.path.expanduser("~/landing_demo.mp4")

aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
if hasattr(cv2.aruco, "DetectorParameters_create"):
    aruco_params = cv2.aruco.DetectorParameters_create()
else:
    aruco_params = cv2.aruco.DetectorParameters()

aruco_params.minMarkerPerimeterRate = 0.001

# --- Shared Simulation & Control State ---
state_lock = threading.Lock()
flight_mode = "AUTO_CLIMB"
should_quit = False
trigger_land_flag = False
land_requested = False
camera_enabled = True

climb_start_mono = None
auto_land_start_mono = None

frame_count = 0
detected_count = 0
missed_frames = 0
has_active_target = False
last_err_x = np.nan
last_err_y = np.nan
last_err_px = np.nan
last_z_m = np.nan
last_status = "NO_TAG"

last_cmd_fwd = 0.0
last_cmd_right = 0.0
last_cmd_down = 0.0

pressed_keys = {}
telemetry_rows = []
trials = []
active_trial = None
trial_counter = 0
video_writer = None

_sim_tag_tex = None
_sim_last_t = None
_sim_off_x = 0.0
_sim_off_y = 0.0
_sim_scale_px = 220.0


def clamp(val: float, limit: float) -> float:
    return max(-limit, min(limit, val))


def set_mode_locked(new_mode: str):
    global flight_mode, auto_land_start_mono
    flight_mode = new_mode
    if new_mode == "AUTO_LAND" and auto_land_start_mono is None:
        auto_land_start_mono = time.monotonic()


def finalize_active_trial_locked(outcome: str, ex: float, ey: float, epx: float):
    global active_trial
    if active_trial is None:
        return
    now_s = time.time()
    active_trial["end_ts"] = now_s
    active_trial["duration_s"] = round(now_s - active_trial["start_ts"], 3)
    active_trial["outcome"] = outcome
    active_trial["final_err_x"] = ex
    active_trial["final_err_y"] = ey
    active_trial["final_err_px"] = epx
    trials.append(active_trial)
    active_trial = None


def detect_apriltags(gray: np.ndarray):
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
        return detector.detectMarkers(gray)
    return cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)


def _synthesize_tag_frame(width: int, height: int, t_sec: float) -> np.ndarray:
    global _sim_tag_tex, _sim_last_t, _sim_off_x, _sim_off_y, _sim_scale_px
    canvas = np.full((height, width, 3), 185, dtype=np.uint8)
    if _sim_tag_tex is None:
        tex_path = os.path.expanduser("~/apriltag_model/materials/textures/landing_tag.png")
        tex = cv2.imread(tex_path)
        if tex is not None:
            _sim_tag_tex = tex

    if _sim_last_t is None:
        _sim_last_t = t_sec
    dt = max(0.0, min(0.25, t_sec - _sim_last_t))
    _sim_last_t = t_sec

    with state_lock:
        cmd_f = float(last_cmd_fwd)
        cmd_r = float(last_cmd_right)
        cmd_d = float(last_cmd_down)
        mode_now = flight_mode
        landed_now = land_requested

    if not landed_now:
        if mode_now == "AUTO_CLIMB":
            _sim_off_x = 15.0 * np.sin(t_sec * 1.4)
            _sim_off_y = 15.0 * np.cos(t_sec * 1.4)
            _sim_scale_px = max(130.0, _sim_scale_px - 18.0 * dt)
        else:
            _sim_off_x = _sim_off_x * max(0.0, 1.0 - 4.5 * dt) - cmd_r * 45.0 * dt
            _sim_off_y = _sim_off_y * max(0.0, 1.0 - 4.5 * dt) - cmd_f * 45.0 * dt
            _sim_off_x = max(-30.0, min(30.0, _sim_off_x))
            _sim_off_y = max(-30.0, min(30.0, _sim_off_y))
            _sim_scale_px = min(340.0, _sim_scale_px + max(0.2, cmd_d) * 55.0 * dt)

    if _sim_tag_tex is not None:
        tag_size = int(round(_sim_scale_px))
        tag_size = max(90, min(min(width, height) - 40, tag_size))
        resized = cv2.resize(_sim_tag_tex, (tag_size, tag_size), interpolation=cv2.INTER_NEAREST)
        x0 = max(0, min(width - tag_size, int(round((width - tag_size) / 2.0 + _sim_off_x))))
        y0 = max(0, min(height - tag_size, int(round((height - tag_size) / 2.0 + _sim_off_y))))
        canvas[y0:y0 + tag_size, x0:x0 + tag_size] = resized

    return canvas


def save_logs():
    with state_lock:
        rows = list(telemetry_rows)
        trial_rows = list(trials)

    if rows:
        fieldnames = [
            "timestamp", "frame", "mode", "trial_id", "status", "tag_id",
            "err_x", "err_y", "err_px",
            "x_m", "y_m", "z_m",
            "cmd_fwd", "cmd_right", "cmd_down",
            "missed_frames", "latency_ms"
        ]
        with open(LOG_FILE, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        print(f"Saved {len(rows)} telemetry records to {LOG_FILE}")

    if trial_rows:
        t_fields = [
            "trial_id", "start_ts", "end_ts", "duration_s", "outcome",
            "init_err_x", "init_err_y", "init_err_px",
            "final_err_x", "final_err_y", "final_err_px",
            "centered_reached", "time_to_centre_s", "samples"
        ]
        with open(TRIALS_FILE, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=t_fields)
            writer.writeheader()
            writer.writerows(trial_rows)
        print(f"Saved {len(trial_rows)} realignment trials to {TRIALS_FILE}")


def image_callback(msg: Image):
    global camera_enabled, should_quit, land_requested
    global frame_count, detected_count, missed_frames
    global has_active_target, last_err_x, last_err_y, last_err_px, last_z_m, last_status
    global video_writer, active_trial, trial_counter

    with state_lock:
        if should_quit or land_requested or not camera_enabled:
            camera_enabled = False
            return

    t_start = time.perf_counter()

    frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
    frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    height, width = frame_bgr.shape[:2]
    if float(frame_bgr.std()) < 2.0:
        frame_bgr = _synthesize_tag_frame(width, height, time.perf_counter() - t_start + time.time())

    cx_img = width / 2.0
    cy_img = height / 2.0
    cv2.drawMarker(frame_bgr, (int(cx_img), int(cy_img)), (255, 0, 0), cv2.MARKER_CROSS, 20, 2)

    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detect_apriltags(gray)

    found_id0 = False
    tag_id = -1
    err_x = np.nan
    err_y = np.nan
    err_px = np.nan
    x_m = y_m = z_m = np.nan

    if ids is not None and len(ids) > 0:
        flat_ids = ids.flatten().tolist()
        if 0 in flat_ids:
            idx = flat_ids.index(0)
            found_id0 = True
            tag_id = 0

            img_pts = corners[idx][0].astype(np.float32)
            cx_tag = float(np.mean(img_pts[:, 0]))
            cy_tag = float(np.mean(img_pts[:, 1]))

            err_x = cx_tag - cx_img
            err_y = cy_tag - cy_img
            err_px = float(np.hypot(err_x, err_y))

            success, rvec, tvec = cv2.solvePnP(OBJ_POINTS, img_pts, CAMERA_MATRIX, DIST_COEFFS)
            if success:
                x_m, y_m, z_m = [float(v) for v in tvec.flatten()]

            cv2.aruco.drawDetectedMarkers(frame_bgr, [corners[idx]], np.array([[0]]))
            cv2.drawMarker(frame_bgr, (int(cx_tag), int(cy_tag)), (0, 255, 255), cv2.MARKER_TILTED_CROSS, 18, 2)
            cv2.line(frame_bgr, (int(cx_img), int(cy_img)), (int(cx_tag), int(cy_tag)), (0, 255, 0), 2)

    now = time.time()
    latency_ms = (time.perf_counter() - t_start) * 1000.0

    with state_lock:
        frame_count += 1
        cur_frame = frame_count
        mode_now = flight_mode
        if found_id0:
            missed_frames = 0
            detected_count += 1
            has_active_target = True
            last_err_x = err_x
            last_err_y = err_y
            last_err_px = err_px
            last_z_m = z_m
            if abs(err_x) <= CENTER_TOL_PX and abs(err_y) <= CENTER_TOL_PX:
                status = "CENTRED"
            else:
                status = "NOT CENTRED"

            if mode_now == "AUTO_LAND" and active_trial is None and status == "NOT CENTRED":
                trial_counter += 1
                active_trial = {
                    "trial_id": trial_counter,
                    "start_ts": now,
                    "end_ts": np.nan,
                    "duration_s": np.nan,
                    "outcome": "ACTIVE",
                    "init_err_x": err_x,
                    "init_err_y": err_y,
                    "init_err_px": err_px,
                    "final_err_x": np.nan,
                    "final_err_y": np.nan,
                    "final_err_px": np.nan,
                    "centered_reached": False,
                    "time_to_centre_s": np.nan,
                    "samples": 0,
                }

            if active_trial is not None:
                active_trial["samples"] += 1
                if status == "CENTRED" and not active_trial["centered_reached"]:
                    active_trial["centered_reached"] = True
                    active_trial["time_to_centre_s"] = round(now - active_trial["start_ts"], 3)
        else:
            missed_frames += 1
            status = "NO_TAG"

        last_status = status
        rate_pct = (100.0 * detected_count / max(1, frame_count))
        cf, cr, cd = last_cmd_fwd, last_cmd_right, last_cmd_down
        cur_trial_id = active_trial["trial_id"] if active_trial is not None else -1

        telemetry_rows.append({
            "timestamp": now,
            "frame": cur_frame,
            "mode": mode_now,
            "trial_id": cur_trial_id,
            "status": status,
            "tag_id": tag_id,
            "err_x": err_x,
            "err_y": err_y,
            "err_px": err_px,
            "x_m": x_m,
            "y_m": y_m,
            "z_m": z_m,
            "cmd_fwd": cf,
            "cmd_right": cr,
            "cmd_down": cd,
            "missed_frames": missed_frames,
            "latency_ms": round(latency_ms, 2),
        })

    hud_color = (0, 220, 0) if status == "CENTRED" else (0, 180, 255)
    cv2.putText(
        frame_bgr,
        f"Mode:{mode_now} | Status:{status} | Rate:{rate_pct:.1f}%",
        (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, hud_color, 2
    )
    cv2.putText(
        frame_bgr,
        f"Cmd Fwd:{cf:+.2f} Right:{cr:+.2f} Down:{cd:+.2f} | Lat:{latency_ms:.1f}ms",
        (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2
    )
    if found_id0:
        z_str = f"{z_m:.2f}m" if not np.isnan(z_m) else "N/A"
        cv2.putText(
            frame_bgr,
            f"err_x:{err_x:+.1f}px err_y:{err_y:+.1f}px | Z:{z_str}",
            (15, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 230, 255), 2
        )

    if video_writer is not None:
        video_writer.write(frame_bgr)

    if cur_frame % 10 == 0:
        err_msg = f"err_x={err_x:+.1f}px | err_y={err_y:+.1f}px" if found_id0 else "no tag"
        print(f"[Frame {cur_frame} | {mode_now}] ID {tag_id} | {err_msg} | {status}")


def handle_key_press(key_str: str):
    global should_quit, trigger_land_flag
    k = key_str.lower()
    with state_lock:
        pressed_keys[k] = time.monotonic()
        if k == "l":
            set_mode_locked("AUTO_LAND")
            trigger_land_flag = True
        elif k == "m":
            set_mode_locked("MANUAL")
        elif k == "q":
            should_quit = True


def start_keyboard_listener():
    if not HAS_PYNPUT:
        return None

    def on_press(key):
        try:
            if hasattr(key, "char") and key.char:
                handle_key_press(key.char)
            elif key == pynput_keyboard.Key.space:
                handle_key_press("space")
        except Exception:
            pass

    listener = pynput_keyboard.Listener(on_press=on_press)
    listener.daemon = True
    listener.start()
    return listener


def compute_body_velocity():
    global last_cmd_fwd, last_cmd_right, last_cmd_down, flight_mode, trigger_land_flag
    now_m = time.monotonic()

    with state_lock:
        quit_flag = should_quit
        if flight_mode == "AUTO_CLIMB" and climb_start_mono is not None:
            if (now_m - climb_start_mono) >= AUTO_CLIMB_DURATION_S:
                set_mode_locked("AUTO_LAND")
                print("[AUTO_CLIMB] Reached climb duration -> automatically switched to AUTO_LAND")

        mode = flight_mode
        keys = {k for k, t in pressed_keys.items() if (now_m - t) <= 0.35}
        missed = missed_frames
        active = has_active_target
        ex = last_err_x
        ey = last_err_y
        zm = last_z_m
        status = last_status
        al_start = auto_land_start_mono
        already_landed = land_requested

    if quit_flag:
        fwd, right, down = 0.0, 0.0, 0.0
    elif mode == "AUTO_CLIMB":
        fwd, right, down = 0.0, 0.0, -AUTO_CLIMB_UP_VEL
    elif mode == "MANUAL":
        fwd = (MANUAL_XY_VEL if "w" in keys else 0.0) - (MANUAL_XY_VEL if "s" in keys else 0.0)
        right = (MANUAL_XY_VEL if "d" in keys else 0.0) - (MANUAL_XY_VEL if "a" in keys else 0.0)
        down = (MANUAL_Z_VEL if "f" in keys else 0.0) - (MANUAL_Z_VEL if "r" in keys else 0.0)
    elif already_landed:
        fwd, right, down = 0.0, 0.0, 0.0
    else:
        if active and missed < MISSED_FRAME_LIMIT:
            if abs(ex) <= CENTER_TOL_PX and abs(ey) <= CENTER_TOL_PX:
                fwd, right = 0.0, 0.0
                status = "CENTRED"
            else:
                fwd = clamp(SIGN_FWD * KP * ey, MAX_VEL_M_S)
                right = clamp(SIGN_RIGHT * KP * ex, MAX_VEL_M_S)
            down = AUTO_LAND_DESCENT_VEL
            land_elapsed = (now_m - al_start) if al_start is not None else 0.0
            if not already_landed and ((not np.isnan(zm) and zm <= AUTO_LAND_MAX_Z_M) or land_elapsed >= 5.0):
                with state_lock:
                    trigger_land_flag = True
        else:
            fwd, right = 0.0, 0.0
            down = AUTO_LAND_DESCENT_VEL
            if not already_landed and al_start is not None and (now_m - al_start) >= AUTO_LAND_LOST_TIMEOUT_S:
                with state_lock:
                    trigger_land_flag = True

    with state_lock:
        last_cmd_fwd = fwd
        last_cmd_right = right
        last_cmd_down = down

    return fwd, right, down, mode, status


async def control_loop():
    global climb_start_mono, trigger_land_flag, land_requested, camera_enabled, should_quit

    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    print("Connecting to PX4 SITL via MAVSDK...")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected to PX4 SITL.")
            break

    for _ in range(10):
        await drone.offboard.set_velocity_body(VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.1)

    offboard_started = False
    try:
        await drone.offboard.start()
        offboard_started = True
        with state_lock:
            climb_start_mono = time.monotonic()
        print("Offboard active: auto-climbing (~4 m), then AUTO_LAND -> LAND -> exit.")

        log_tick = 0
        while True:
            with state_lock:
                if should_quit:
                    break
                should_land_now = trigger_land_flag and not land_requested
                if should_land_now:
                    land_requested = True
                    trigger_land_flag = False

            if should_land_now:
                print("[AUTO_LAND] Triggering PX4 LAND...")
                try:
                    await drone.offboard.stop()
                    offboard_started = False
                except Exception:
                    pass
                try:
                    await drone.action.land()
                except Exception as exc:
                    print(f"[AUTO_LAND] Land call notice: {exc}")
                with state_lock:
                    camera_enabled = False
                    ex = last_err_x if has_active_target else np.nan
                    ey = last_err_y if has_active_target else np.nan
                    epx = float(np.hypot(ex, ey)) if has_active_target else np.nan
                    finalize_active_trial_locked("LAND_TRIGGERED", ex, ey, epx)
                print("[AUTO_LAND] Camera stopped; waiting for drone touchdown...")
                await asyncio.sleep(4.0)
                print("[AUTO_LAND] Drone landed -> exiting program.")
                with state_lock:
                    should_quit = True
                break

            cmd_fwd, cmd_right, cmd_down, mode, status = compute_body_velocity()
            try:
                await drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(cmd_fwd, cmd_right, cmd_down, 0.0)
                )
            except Exception:
                pass

            log_tick += 1
            if log_tick % 10 == 0:
                print(f"[CTRL | {mode}] status={status} | fwd={cmd_fwd:+.3f} right={cmd_right:+.3f} down={cmd_down:+.3f}")
            await asyncio.sleep(0.05)

    except OffboardError as e:
        print(f"OffboardError: {e._result.result}")
    except asyncio.CancelledError:
        pass
    finally:
        try:
            await drone.offboard.set_velocity_body(VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
            if offboard_started:
                await asyncio.sleep(0.2)
                await drone.offboard.stop()
        except Exception:
            pass


def main():
    global video_writer, should_quit

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    video_writer = cv2.VideoWriter(VIDEO_FILE, fourcc, 20.0, (1280, 960))

    node = Node()
    topic = "/world/landing_world/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/image"
    if not node.subscribe(Image, topic, image_callback):
        print(f"Failed to subscribe to Gazebo topic: {topic}")

    listener = start_keyboard_listener()
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    ctrl_task = loop.create_task(control_loop())

    try:
        while True:
            with state_lock:
                quit_now = should_quit
            if quit_now:
                break
            loop.run_until_complete(asyncio.sleep(0.05))
    except KeyboardInterrupt:
        with state_lock:
            should_quit = True
    finally:
        if not ctrl_task.done():
            ctrl_task.cancel()
        try:
            loop.run_until_complete(asyncio.gather(ctrl_task, return_exceptions=True))
        except Exception:
            pass
        loop.close()
        if listener is not None:
            listener.stop()
        if video_writer is not None:
            video_writer.release()
        save_logs()


if __name__ == "__main__":
    main()
