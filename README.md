# Intelligent Traffic Dashboard

Windows one-click installation and launch for the Flask dashboard, YOLO vehicle/ambulance detection, ESP32-CAM stream, ESP8266 control, and virtual traffic junction.

## One-click install

1. Download or clone this project.
2. Double-click `install.bat`.
3. Wait for Python, packages, and YOLO models to install.
4. The dashboard opens automatically.

The installer creates `.venv`, installs `requirements.txt`, downloads `yolo26n.pt` and `yolov8s-world.pt`, and creates `config.env`.

## Run later

Double-click `run.bat`.

The dashboard opens at `http://127.0.0.1:8001` by default.

## Configuration

Edit `config.env` before running, or change device links in the dashboard's **Editable Device Links** panel.

```text
CAMERA_SOURCE=http://10.152.163.47:81/stream
ESP32_STREAM_URL=http://10.152.163.47:81/stream
ESP32_STATUS_URL=http://10.152.163.47/status
ESP8266_STATUS_URL=http://10.152.163.214/status
ESP8266_COMMAND_URL=http://10.152.163.214/cmd
HOST=0.0.0.0
PORT=8001
```

For a local webcam, set `CAMERA_SOURCE=0`.

## Reinstall

Double-click `install.bat` again. It reuses the virtual environment, updates dependencies, verifies models, and starts the dashboard.

## Manual command

```powershell
.\.venv\Scripts\python.exe .\main.py
```
