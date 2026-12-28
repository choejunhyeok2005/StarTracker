"""
services/web_server.py

Flask web server

- /            MJPEG camera stream (unchanged)
- /health      health check
- /ui          dashboard: status, recent events, exposure time
- /api/status  dashboard status (JSON)
- /api/settings  GET, or POST JSON with exposure_seconds and/or frame_count,
                 or {"reset": true} for the config.py values

The settings POST only accepts application/json. A plain HTML form on another
site cannot send that without a CORS preflight, which this server never
answers, so a page elsewhere cannot change the exposure.
"""

from pathlib import Path

from flask import Flask, Response, jsonify, request

from services.dashboard_status import build_status

DASHBOARD_PAGE = Path(__file__).with_name("dashboard.html")


def create_streaming_app(camera_manager, tracking=None, settings=None):
    """Flask app for the camera stream and, with tracking, the dashboard."""

    app = Flask(__name__)

    @app.route("/")
    def video_feed():
        """MJPEG 스트림 제공."""
        return Response(
            camera_manager.generate_frames(),
            mimetype="multipart/x-mixed-replace; boundary=frame",
        )

    @app.route("/health")
    def health():
        """헬스 체크 엔드포인트."""
        streaming = getattr(camera_manager, "is_streaming", None)
        return {"status": "running", "streaming": bool(streaming()) if callable(streaming) else False}

    if tracking is None:
        return app

    page = DASHBOARD_PAGE.read_text(encoding="utf-8")

    @app.route("/ui")
    def dashboard():
        return Response(page, mimetype="text/html")

    @app.route("/api/status")
    def status():
        response = jsonify(build_status(tracking, camera_manager, settings))
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.route("/api/settings", methods=["GET", "POST"])
    def capture_settings():
        if settings is None:
            return jsonify(error="설정을 바꿀 수 없습니다."), 503
        if request.method == "POST":
            if not request.is_json:
                return jsonify(error="JSON으로 보내야 합니다."), 415
            body = request.get_json(silent=True)
            if not isinstance(body, dict):
                return jsonify(error="JSON 객체여야 합니다."), 400
            try:
                if body.get("reset") is True and len(body) == 1:
                    return jsonify(settings.reset())
                if not body or "reset" in body:
                    return jsonify(error="exposure_seconds, frame_count 또는 reset이 필요합니다."), 400
                return jsonify(settings.update(body))
            except ValueError as error:
                return jsonify(error=str(error)), 400
            except OSError as error:
                return jsonify(error=f"설정 파일을 저장하지 못했습니다: {error}"), 500
        return jsonify(settings.snapshot())

    return app
