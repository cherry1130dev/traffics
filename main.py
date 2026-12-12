import json
import os
import threading
import time
from collections import defaultdict
from datetime import datetime, timezone
from urllib.parse import urlparse

import cv2
import numpy as np
import requests
from flask import Flask, Response, jsonify, render_template, request
from ultralytics import YOLO


PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))


def load_config_env():
    path = os.path.join(PROJECT_ROOT, "config.env")
    if not os.path.isfile(path):
        return
    with open(path, encoding="utf-8") as config_file:
        for raw_line in config_file:
            line = raw_line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            key = key.strip()
            value = value.strip().strip("\"").strip("'")
            if key:
                os.environ.setdefault(key, value)


load_config_env()

DEFAULT_DEVICE_URLS = {
    "camera_source": os.getenv(
        "CAMERA_SOURCE", "http://10.152.163.47:81/stream"
    ),
    "esp32_stream": os.getenv(
        "ESP32_STREAM_URL", "http://10.152.163.47:81/stream"
    ),
    "esp32_status": os.getenv(
        "ESP32_STATUS_URL", "http://10.152.163.47/status"
    ),
    "esp8266_status": os.getenv(
        "ESP8266_STATUS_URL", "http://10.152.163.214/status"
    ),
    "esp8266_command": os.getenv(
        "ESP8266_COMMAND_URL", "http://10.152.163.214/cmd"
    ),
}

# ThingSpeak Configuration (Channel ID: 3594877)
THINGSPEAK_CHANNEL_ID = os.getenv("THINGSPEAK_CHANNEL_ID", "3594877")
THINGSPEAK_WRITE_API_KEY = os.getenv("THINGSPEAK_WRITE_API_KEY", "LQI4JR1MN3F5ZHGF")
THINGSPEAK_UPDATE_URL = "https://api.thingspeak.com/update.json"
THINGSPEAK_INTERVAL_SECONDS = max(16.0, float(os.getenv("THINGSPEAK_INTERVAL_SECONDS", "16")))

YOLO_MODEL = os.getenv("YOLO_MODEL", "yolo26n.pt")
AMBULANCE_MODEL = os.getenv("AMBULANCE_MODEL", "yolov8s-world.pt")
CONFIDENCE_THRESHOLD = float(os.getenv("VEHICLE_CONFIDENCE", "0.4"))
AMBULANCE_CONFIDENCE = float(
    os.getenv("AMBULANCE_CONFIDENCE", "0.25")
)
LINE_Y_RATIO = float(os.getenv("COUNT_LINE_Y_RATIO", "0.6"))
DEVICE_TIMEOUT_SECONDS = float(os.getenv("DEVICE_TIMEOUT_SECONDS", "3"))
FRAME_SKIP = max(1, int(os.getenv("FRAME_SKIP", "2")))
RECONNECT_DELAY_SECONDS = float(os.getenv("RECONNECT_DELAY_SECONDS", "2.0"))
AUTO_AMBULANCE_CMD = os.getenv("AUTO_AMBULANCE_CMD", "").strip()
AMBULANCE_COOLDOWN_SECONDS = float(os.getenv("AMBULANCE_COOLDOWN_SECONDS", "15"))

VEHICLE_CLASSES = {"bicycle", "car", "motorcycle", "bus", "truck"}

state_lock = threading.Lock()
camera_thread_started = False
camera_thread_source = None
camera_stop_event = threading.Event()
thingspeak_thread_started = False
last_auto_ambulance_ts = 0.0

state = {
    "camera": {
        "status": "starting",
        "source": DEFAULT_DEVICE_URLS["camera_source"],
        "error": None,
        "last_frame_at": None,
    },
    "vehicle": {
        "total": 0,
        "class_counts": {},
        "last_detected_at": None,
    },
    "ambulance": {
        "detected": False,
        "confidence": 0.0,
        "count": 0,
        "last_detected_at": None,
    },
    "ir": {
        "north": 0,
        "south": 0,
        "total": 0,
        "last_update_at": None,
    },
    "traffic": {
        "status": "unknown",
        "last_update_at": None,
    },
    "thingspeak": {
        "channel_id": THINGSPEAK_CHANNEL_ID,
        "enabled": bool(THINGSPEAK_WRITE_API_KEY),
        "last_entry_id": None,
        "last_upload_at": None,
        "error": None,
    },
    "devices": dict(DEFAULT_DEVICE_URLS),
    "junction": {
        "phase": "UNKNOWN",
        "state": "UNKNOWN",
        "mode": "UNKNOWN",
        "remaining_ms": 0,
        "lights": {"R1": "R", "R2": "R", "R3": "R", "R4": "R"},
        "last_update_at": None,
    },
    "frame_jpeg": None,
}


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def update_state(section, values):
    with state_lock:
        state[section].update(values)


def get_state_snapshot():
    with state_lock:
        snapshot = {
            key: value
            for key, value in state.items()
            if key != "frame_jpeg"
        }
        return json.loads(json.dumps(snapshot))


def get_latest_frame():
    with state_lock:
        return state["frame_jpeg"]


def get_device_url(name):
    with state_lock:
        return state["devices"].get(name, DEFAULT_DEVICE_URLS[name])


def validate_http_url(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("URL is required")
    value = value.strip()
    parsed = urlparse(value)
    if parsed.scheme not in {"http", "https"} or not parsed.netloc:
        raise ValueError("URL must start with http:// or https://")
    return value


def validate_camera_source(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("Camera source is required")
    value = value.strip()
    if value.isdigit():
        return value
    return validate_http_url(value)


def derive_junction_lights(telemetry):
    lights = telemetry.get("lights")
    if isinstance(lights, dict):
        return {
            road: str(lights.get(road, "R")).upper()[:1]
            for road in ("R1", "R2", "R3", "R4")
        }

    phase = str(telemetry.get("phase", "")).upper()
    light_state = str(telemetry.get("state", "")).upper()
    if phase == "A":
        r1 = r3 = "G" if light_state == "GREEN" else "Y" if light_state == "YELLOW" else "R"
        r2 = r4 = "R"
    elif phase == "B":
        r1 = r3 = "R"
        r2 = r4 = "G" if light_state == "GREEN" else "Y" if light_state == "YELLOW" else "R"
    else:
        r1 = r2 = r3 = r4 = "R"
    return {"R1": r1, "R2": r2, "R3": r3, "R4": r4}


def update_junction_from_payload(payload):
    if not isinstance(payload, dict):
        return
    telemetry = payload.get("arduino") if isinstance(payload.get("arduino"), dict) else None
    if telemetry is None and isinstance(payload.get("telemetry"), dict):
        telemetry = payload.get("telemetry")
    if telemetry is None:
        telemetry = payload

    if not any(k in telemetry for k in ("phase", "state", "mode", "lights", "remaining_ms")):
        return

    update_state(
        "junction",
        {
            "phase": telemetry.get("phase", "UNKNOWN"),
            "state": telemetry.get("state", "UNKNOWN"),
            "mode": telemetry.get("mode", "UNKNOWN"),
            "remaining_ms": telemetry.get("remaining_ms", 0),
            "lights": derive_junction_lights(telemetry),
            "last_update_at": utc_now(),
        },
    )


def update_ir_from_esp8266(payload):
    if not isinstance(payload, dict):
        return
    ir = payload.get("ir")
    if isinstance(ir, dict):
        try:
            north = int(ir.get("north", 0))
            south = int(ir.get("south", 0))
            total = int(ir.get("total", north + south))
            update_state(
                "ir",
                {
                    "north": north,
                    "south": south,
                    "total": total,
                    "last_update_at": utc_now(),
                },
            )
        except (TypeError, ValueError):
            pass


def trigger_auto_ambulance_command():
    global last_auto_ambulance_ts
    if not AUTO_AMBULANCE_CMD:
        return
    now = time.monotonic()
    if (now - last_auto_ambulance_ts) < AMBULANCE_COOLDOWN_SECONDS:
        return
    last_auto_ambulance_ts = now
    try:
        requests.get(
            get_device_url("esp8266_command"),
            params={"c": AUTO_AMBULANCE_CMD},
            timeout=DEVICE_TIMEOUT_SECONDS,
        )
    except requests.RequestException:
        pass


def push_to_thingspeak():
    if not THINGSPEAK_WRITE_API_KEY:
        return

    with state_lock:
        payload = {
            "api_key": THINGSPEAK_WRITE_API_KEY,
            "field1": state["vehicle"]["total"],
            "field2": state["ir"]["total"],
            "field3": state["ir"]["north"],
            "field4": state["ir"]["south"],
            "field5": state["ambulance"]["count"],
            "field6": 1 if state["ambulance"]["detected"] else 0,
        }

    try:
        response = requests.post(
            THINGSPEAK_UPDATE_URL,
            data=payload,
            timeout=5,
        )
        response.raise_for_status()
        data = response.json()
        entry_id = data.get("entry_id") if isinstance(data, dict) else None
        if not entry_id:
            update_state(
                "thingspeak",
                {
                    "error": "ThingSpeak rejected update (check API key or 15s rate limit)",
                },
            )
            return
        update_state(
            "thingspeak",
            {
                "last_entry_id": entry_id,
                "last_upload_at": utc_now(),
                "error": None,
            },
        )
    except Exception as exc:
        update_state("thingspeak", {"error": str(exc)})


def thingspeak_worker():
    while True:
        time.sleep(THINGSPEAK_INTERVAL_SECONDS)
        push_to_thingspeak()


def start_thingspeak_worker():
    global thingspeak_thread_started
    with state_lock:
        if thingspeak_thread_started or not THINGSPEAK_WRITE_API_KEY:
            return
        thingspeak_thread_started = True
    threading.Thread(
        target=thingspeak_worker,
        name="thingspeak-worker",
        daemon=True,
    ).start()


def set_latest_frame(frame):
    ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
    if not ok:
        return
    with state_lock:
        state["frame_jpeg"] = encoded.tobytes()


def read_mjpeg_frames(url, stop_event):
    response = requests.get(
        url,
        stream=True,
        timeout=(5, 10),
    )
    response.raise_for_status()
    buffer = bytearray()
    jpeg_start = b"\xff\xd8"
    jpeg_end = b"\xff\xd9"

    try:
        for chunk in response.iter_content(chunk_size=4096):
            if stop_event.is_set():
                break
            if not chunk:
                continue
            buffer.extend(chunk)

            while True:
                start = buffer.find(jpeg_start)
                if start < 0:
                    if len(buffer) > 65536:
                        del buffer[:-4096]
                    break
                end = buffer.find(jpeg_end, start + 2)
                if end < 0:
                    if start > 0:
                        del buffer[:start]
                    break

                jpeg = bytes(buffer[start:end + 2])
                del buffer[:end + 2]
                frame = cv2.imdecode(
                    np.frombuffer(jpeg, dtype="uint8"),
                    cv2.IMREAD_COLOR,
                )
                if frame is not None:
                    yield frame
    finally:
        response.close()


def camera_worker(stop_event, camera_source):
    model = None
    ambulance_model = None
    capture = None
    counted_ids = set()
    prev_centers = {}
    class_counts = defaultdict(int)
    total_count = 0
    frame_index = 0
    last_boxes = []
    last_amb_boxes = []

    try:
        model = YOLO(YOLO_MODEL)
        ambulance_model = YOLO(AMBULANCE_MODEL)
        if hasattr(ambulance_model, "set_classes"):
            ambulance_model.set_classes(["ambulance"])

        is_url_source = camera_source.startswith(("http://", "https://"))
        webcam_idx = None if is_url_source else int(camera_source)

        while not stop_event.is_set():
            update_state(
                "camera",
                {
                    "status": "connecting",
                    "error": None,
                },
            )
            frames = None
            try:
                if is_url_source:
                    frames = read_mjpeg_frames(camera_source, stop_event)
                else:
                    if capture is not None:
                        capture.release()
                    capture = cv2.VideoCapture(webcam_idx)
                    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    if not capture.isOpened():
                        raise RuntimeError(f"Could not open camera source: {camera_source}")

                update_state(
                    "camera",
                    {
                        "status": "online",
                        "error": None,
                    },
                )

                while not stop_event.is_set():
                    if is_url_source:
                        try:
                            frame = next(frames)
                        except StopIteration:
                            raise RuntimeError("ESP32-CAM stream ended")
                    else:
                        ok, frame = capture.read()
                        if not ok or frame is None:
                            raise RuntimeError("Webcam returned no frame")

                    if frame is None:
                        raise RuntimeError("Camera returned empty frame")

                    frame_index += 1
                    height, width = frame.shape[:2]
                    line_y = int(height * LINE_Y_RATIO)
                    cv2.line(frame, (0, line_y), (width, line_y), (0, 255, 255), 2)

                    ambulance_detected = False
                    ambulance_confidence = 0.0

                    if frame_index % FRAME_SKIP == 0:
                        results = model.track(
                            frame,
                            persist=True,
                            verbose=False,
                            conf=CONFIDENCE_THRESHOLD,
                        )[0]
                        ambulance_results = ambulance_model.predict(
                            frame,
                            verbose=False,
                            conf=AMBULANCE_CONFIDENCE,
                        )[0]

                        current_boxes = []
                        if results.boxes is not None:
                            boxes = results.boxes.xyxy.cpu().numpy()
                            class_ids = results.boxes.cls.cpu().numpy().astype(int)
                            confidences = results.boxes.conf.cpu().numpy()
                            track_ids = (
                                results.boxes.id.cpu().numpy().astype(int)
                                if results.boxes.id is not None
                                else [None] * len(boxes)
                            )

                            for box, class_id, confidence, track_id in zip(
                                boxes, class_ids, confidences, track_ids
                            ):
                                label = model.names[int(class_id)]
                                if label not in VEHICLE_CLASSES:
                                    continue

                                x1, y1, x2, y2 = map(int, box)
                                center_y = (y1 + y2) // 2

                                if track_id is not None:
                                    previous_y = prev_centers.get(track_id)
                                    prev_centers[track_id] = center_y
                                    if (
                                        previous_y is not None
                                        and track_id not in counted_ids
                                        and (
                                            (previous_y < line_y <= center_y)
                                            or (previous_y > line_y >= center_y)
                                        )
                                    ):
                                        counted_ids.add(track_id)
                                        class_counts[label] += 1
                                        total_count += 1
                                        update_state(
                                            "vehicle",
                                            {
                                                "total": total_count,
                                                "class_counts": dict(class_counts),
                                                "last_detected_at": utc_now(),
                                            },
                                        )

                                current_boxes.append((x1, y1, x2, y2, label, float(confidence)))
                        last_boxes = current_boxes

                        current_amb = []
                        if ambulance_results.boxes is not None:
                            amb_boxes = ambulance_results.boxes.xyxy.cpu().numpy()
                            amb_confs = ambulance_results.boxes.conf.cpu().numpy()
                            amb_classes = ambulance_results.boxes.cls.cpu().numpy().astype(int)
                            for box, class_id, confidence in zip(
                                amb_boxes, amb_classes, amb_confs
                            ):
                                label = ambulance_model.names[int(class_id)].lower()
                                if "ambulance" not in label:
                                    continue
                                x1, y1, x2, y2 = map(int, box)
                                current_amb.append((x1, y1, x2, y2, float(confidence)))
                        last_amb_boxes = current_amb

                    for x1, y1, x2, y2, label, confidence in last_boxes:
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 200, 0), 2)
                        cv2.putText(
                            frame,
                            f"{label} {confidence:.2f}",
                            (x1, max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.55,
                            (0, 200, 0),
                            2,
                        )

                    for x1, y1, x2, y2, confidence in last_amb_boxes:
                        ambulance_detected = True
                        ambulance_confidence = max(ambulance_confidence, confidence)
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 3)
                        cv2.putText(
                            frame,
                            f"AMBULANCE {confidence:.2f}",
                            (x1, max(25, y1 - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.7,
                            (0, 0, 255),
                            2,
                        )

                    if ambulance_detected:
                        with state_lock:
                            previous = state["ambulance"]["detected"]
                            state["ambulance"].update(
                                {
                                    "detected": True,
                                    "confidence": ambulance_confidence,
                                    "count": (
                                        state["ambulance"]["count"] + (0 if previous else 1)
                                    ),
                                    "last_detected_at": utc_now(),
                                }
                            )
                        trigger_auto_ambulance_command()
                    else:
                        update_state("ambulance", {"detected": False})

                    cv2.putText(
                        frame,
                        f"Vehicles counted: {total_count}",
                        (15, 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (255, 255, 255),
                        2,
                    )
                    set_latest_frame(frame)
                    update_state(
                        "camera",
                        {
                            "status": "online",
                            "error": None,
                            "last_frame_at": utc_now(),
                        },
                    )

            except Exception as stream_exc:
                if stop_event.is_set():
                    break
                update_state(
                    "camera",
                    {
                        "status": "reconnecting",
                        "error": str(stream_exc),
                    },
                )
                stop_event.wait(RECONNECT_DELAY_SECONDS)

    except Exception as exc:
        if not stop_event.is_set():
            update_state(
                "camera",
                {
                    "status": "error",
                    "error": str(exc),
                },
            )
    finally:
        if capture is not None:
            capture.release()


def start_camera_worker(source=None, restart=False):
    global camera_thread_started, camera_thread_source, camera_stop_event
    source = source or get_device_url("camera_source")
    with state_lock:
        if camera_thread_started and not restart and source == camera_thread_source:
            return
        if camera_thread_started:
            camera_stop_event.set()
        camera_stop_event = threading.Event()
        stop_event = camera_stop_event
        camera_thread_source = source
        camera_thread_started = True
    update_state("camera", {"source": source})
    threading.Thread(
        target=camera_worker,
        args=(stop_event, source),
        name="camera-worker",
        daemon=True,
    ).start()


def create_app():
    app = Flask(__name__)

    @app.get("/")
    def dashboard():
        return render_template("dashboard.html")

    @app.get("/api/status")
    def api_status():
        return jsonify(get_state_snapshot())

    @app.get("/api/settings")
    def get_settings():
        with state_lock:
            return jsonify(dict(state["devices"]))

    @app.post("/api/settings")
    def save_settings():
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict):
            return jsonify({"error": "JSON body required"}), 400

        try:
            updates = {}
            for name in DEFAULT_DEVICE_URLS:
                if name not in payload:
                    continue
                updates[name] = (
                    validate_camera_source(payload[name])
                    if name == "camera_source"
                    else validate_http_url(payload[name])
                )
        except ValueError as exc:
            return jsonify({"error": str(exc)}), 400

        if not updates:
            return jsonify({"error": "No device URLs provided"}), 400

        with state_lock:
            state["devices"].update(updates)
            devices = dict(state["devices"])

        next_cam_source = updates.get("camera_source") or (
            updates.get("esp32_stream") if "esp32_stream" in updates else None
        )
        if next_cam_source:
            start_camera_worker(next_cam_source, restart=True)

        return jsonify({"status": "ok", "devices": devices})

    @app.get("/api/frame")
    def api_frame():
        frame = get_latest_frame()
        if frame is None:
            return jsonify({"error": "No camera frame available"}), 503
        return Response(frame, mimetype="image/jpeg")

    @app.post("/api/vehicle/count")
    def receive_ir_count():
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict):
            return jsonify({"error": "JSON body required"}), 400

        count = payload.get("count", payload.get("vehicle_count"))
        if count is None:
            return jsonify({"error": "Missing count"}), 400

        try:
            count = int(count)
        except (TypeError, ValueError):
            return jsonify({"error": "count must be an integer"}), 400
        if count < 0:
            return jsonify({"error": "count cannot be negative"}), 400

        north = payload.get("north_ir_count", 0)
        south = payload.get("south_ir_count", 0)
        try:
            north = int(north)
            south = int(south)
        except (TypeError, ValueError):
            return jsonify({"error": "IR counts must be integers"}), 400

        update_state(
            "ir",
            {
                "north": north,
                "south": south,
                "total": count,
                "last_update_at": utc_now(),
            },
        )
        return jsonify({"status": "ok", "count": count})

    @app.get("/api/esp32/status")
    def esp32_status():
        try:
            response = requests.get(
                get_device_url("esp32_status"),
                timeout=DEVICE_TIMEOUT_SECONDS,
            )
            response.raise_for_status()
            payload = response.json()
            update_junction_from_payload(payload)
            return jsonify(payload)
        except requests.RequestException as exc:
            return jsonify({"error": str(exc)}), 502
        except ValueError:
            return jsonify({"error": "ESP32-CAM returned invalid JSON"}), 502

    @app.get("/api/esp8266/status")
    def esp8266_status():
        try:
            response = requests.get(
                get_device_url("esp8266_status"),
                timeout=DEVICE_TIMEOUT_SECONDS,
            )
            response.raise_for_status()
            payload = response.json()
            update_state(
                "traffic",
                {
                    "status": payload,
                    "last_update_at": utc_now(),
                },
            )
            update_ir_from_esp8266(payload)
            update_junction_from_payload(payload)
            return jsonify(payload)
        except requests.RequestException as exc:
            return jsonify({"error": str(exc)}), 502
        except ValueError:
            return jsonify({"error": "ESP8266 returned invalid JSON"}), 502

    @app.post("/api/control")
    def control_traffic():
        payload = request.get_json(silent=True)
        command = payload.get("command") if isinstance(payload, dict) else None
        if not isinstance(command, str) or not command.strip():
            return jsonify({"error": "command is required"}), 400

        command = command.strip()
        if "\n" in command or "\r" in command or len(command) > 100:
            return jsonify({"error": "Invalid command"}), 400

        try:
            response = requests.get(
                get_device_url("esp8266_command"),
                params={"c": command},
                timeout=DEVICE_TIMEOUT_SECONDS,
            )
            response.raise_for_status()
            return jsonify(
                {
                    "status": "ok",
                    "command": command,
                    "device": response.json(),
                }
            )
        except requests.RequestException as exc:
            return jsonify({"error": str(exc)}), 502
        except ValueError:
            return jsonify({"error": "ESP8266 returned invalid JSON"}), 502

    start_camera_worker(get_device_url("camera_source"))
    start_thingspeak_worker()
    return app


app = create_app()


if __name__ == "__main__":
    app.run(
        host=os.getenv("HOST", "0.0.0.0"),
        port=int(os.getenv("PORT", "8000")),
        debug=False,
        use_reloader=False,
    )