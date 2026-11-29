import io
import socket
import threading
import av
import cv2
import numpy as np
from flask import Flask, Response, jsonify, render_template

app = Flask(__name__)

latest_xyz = np.empty((0, 3), dtype=np.float32)
slam_lock = threading.Lock()


def udp_lidar_listener():
    global latest_xyz

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 9876))
    print("[SLAM UDP] Listening on port 9876...")

    while True:
        data, _ = sock.recvfrom(65535)
        n_floats = len(data) // 4
        if n_floats < 3:
            continue
        xyz = np.frombuffer(data[: (n_floats // 3) * 12], dtype=np.float32).reshape(-1, 3)
        finite = np.isfinite(xyz).all(axis=1)
        clean_xyz = xyz[finite].copy()

        with slam_lock:
            latest_xyz = clean_xyz


def generate_camera_frames():
    sdp_config = (
        "v=0\n"
        "o=- 0 0 IN IP4 127.0.0.1\n"
        "s=Unitree Go2 Camera Stream\n"
        "c=IN IP4 230.1.1.1\n"
        "t=0 0\n"
        "m=video 1720 RTP/AVP 96\n"
        "a=rtpmap:96 H264/90000\n"
    )
    sdp_file = io.BytesIO(sdp_config.encode("utf-8"))

    try:
        container = av.open(
            sdp_file,
            format="sdp",
            options={
                "protocol_whitelist": "file,udp,rtp",
                "localaddr": "192.168.123.50",
            },
        )
        stream = container.streams.video
        for frame in container.decode(stream):
            img = frame.to_ndarray(format="bgr24")
            ret, buffer = cv2.imencode(".jpg", img)
            if ret:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n\r\n" + buffer.tobytes() + b"\r\n"
                )
    except Exception as e:
        print(f"Camera streaming error: {e}")


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/slam_points")
def slam_points():
    with slam_lock:
        pts = latest_xyz.copy()
    return Response(
        pts.tobytes(),
        mimetype="application/octet-stream",
        headers={"X-Point-Count": str(len(pts)), "Cache-Control": "no-store"},
    )


@app.route("/slam_points_json")
def slam_points_json():
    with slam_lock:
        pts = latest_xyz.tolist()
    return jsonify({"points": pts})


@app.route("/video_feed")
def video_feed():
    return Response(
        generate_camera_frames(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
    )


if __name__ == "__main__":
    threading.Thread(target=udp_lidar_listener, daemon=True).start()
    app.run(host="0.0.0.0", port=5000, threaded=True)
