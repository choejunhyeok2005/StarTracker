"""Web dashboard: exposure setting, status snapshot and HTTP routes."""
import importlib.util
import json
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

import config
from camera.camera_manager import CameraManager
from services.capture_settings import CaptureSettings
from services.dashboard_status import build_status
from services.tracking_logger import TrackingLogger
from tests.test_long_exposure_camera import stateful_camera
from tests.test_tracking_runtime import make_runtime_manager

HAS_FLASK = importlib.util.find_spec("flask") is not None


class ExposureSettingTestCase(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "capture_settings.json"
        values = patch.multiple(config, PIPELINED_EXPOSURE_SECONDS=10.0,
                                PIPELINED_EXPOSURE_MIN_SECONDS=1.0,
                                PIPELINED_EXPOSURE_MAX_SECONDS=120.0,
                                PIPELINED_FRAME_COUNT=6,
                                PIPELINED_FRAME_COUNT_MIN=1,
                                PIPELINED_FRAME_COUNT_MAX=100)
        values.start()
        self.addCleanup(values.stop)


class CaptureSettingsTests(ExposureSettingTestCase):
    def test_set_saves_the_value_and_changes_the_running_config(self):
        settings = CaptureSettings(self.path)
        self.assertEqual(settings.set_exposure_seconds("20"), 20.0)
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 20.0)
        self.assertEqual(json.loads(self.path.read_text(encoding="utf-8")),
                         {"exposure_seconds": 20.0})
        self.assertEqual(settings.snapshot()["source"], str(self.path))
        self.assertEqual(settings.snapshot()["default_exposure_seconds"], 10.0)

    def test_saved_value_overrides_config_at_the_next_start(self):
        self.path.write_text('{"exposure_seconds": 30}', encoding="utf-8")
        settings = CaptureSettings(self.path)
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 30.0)
        self.assertEqual(settings.defaults["exposure_seconds"], 10.0)

    def test_bad_saved_file_is_ignored(self):
        for text in ("not json", '{"exposure_seconds": 999}', '{"other": 1}'):
            with self.subTest(text=text):
                self.path.write_text(text, encoding="utf-8")
                settings = CaptureSettings(self.path)
                self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 10.0)
                self.assertEqual(settings.source, "config.py")

    def test_rejected_values_change_nothing(self):
        settings = CaptureSettings(self.path)
        for value in (0.5, 120.5, -3, math.nan, math.inf, "abc", None, True, [10]):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    settings.set_exposure_seconds(value)
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 10.0)
        self.assertFalse(self.path.exists())

    def test_limits_are_inclusive(self):
        settings = CaptureSettings(self.path)
        self.assertEqual(settings.set_exposure_seconds(1), 1.0)
        self.assertEqual(settings.set_exposure_seconds(120), 120.0)

    def test_reset_removes_the_file_and_restores_config_values(self):
        settings = CaptureSettings(self.path)
        settings.update({"exposure_seconds": 45, "frame_count": 12})
        snapshot = settings.reset()
        self.assertEqual((snapshot["exposure_seconds"], snapshot["frame_count"]), (10.0, 6))
        self.assertFalse(self.path.exists())
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 10.0)
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 6)
        self.assertEqual(snapshot["source"], "config.py")
        self.assertEqual(snapshot["saved"], [])
        settings.reset()  # nothing to remove


class FrameCountSettingsTests(ExposureSettingTestCase):
    def test_frame_count_is_saved_next_to_the_exposure(self):
        settings = CaptureSettings(self.path)
        settings.set_exposure_seconds(20)
        self.assertEqual(settings.set_frame_count("12"), 12)
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 12)
        self.assertEqual(json.loads(self.path.read_text(encoding="utf-8")),
                         {"exposure_seconds": 20.0, "frame_count": 12})
        snapshot = settings.snapshot()
        self.assertEqual(snapshot["total_exposure_seconds"], 240.0)
        self.assertEqual(snapshot["saved"], ["exposure_seconds", "frame_count"])
        self.assertEqual(snapshot["default_frame_count"], 6)

    def test_accepted_and_rejected_frame_counts(self):
        settings = CaptureSettings(self.path)
        for value, expected in ((1, 1), (100, 100), ("12", 12), (" 7 ", 7), (8.0, 8)):
            with self.subTest(value=value):
                self.assertEqual(settings.set_frame_count(value), expected)
        for value in (0, 101, -1, 12.5, "12.5", "abc", "", True, None, [3], math.nan, "²"):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    settings.set_frame_count(value)
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 8)

    def test_one_bad_value_changes_nothing(self):
        settings = CaptureSettings(self.path)
        for changes in ({"exposure_seconds": 20, "frame_count": 0},
                        {"exposure_seconds": 999, "frame_count": 12},
                        {"frame_count": 12, "gain": 4}, {}, None):
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    settings.update(changes)
        self.assertEqual((config.PIPELINED_EXPOSURE_SECONDS, config.PIPELINED_FRAME_COUNT),
                         (10.0, 6))
        self.assertFalse(self.path.exists())

    def test_unchanged_value_keeps_following_config(self):
        self.path.write_text('{"frame_count": 9}', encoding="utf-8")
        settings = CaptureSettings(self.path)
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 9)
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 10.0)
        self.assertEqual(settings.snapshot()["saved"], ["frame_count"])

    def test_first_version_file_still_loads(self):
        self.path.write_text('{"exposure_seconds": 30.0}\n', encoding="utf-8")
        CaptureSettings(self.path)
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 30.0)
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 6)

    def test_bad_frame_count_in_file_keeps_the_good_exposure(self):
        self.path.write_text('{"exposure_seconds": 30, "frame_count": 500}', encoding="utf-8")
        settings = CaptureSettings(self.path)
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 30.0)
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 6)
        self.assertEqual(settings.snapshot()["saved"], ["exposure_seconds"])


class SequenceExposureTests(ExposureSettingTestCase):
    def test_change_during_a_sequence_applies_to_the_next_one(self):
        manager, camera, _motor, logger = make_runtime_manager()
        manager.is_tracking = True
        manager._get_observation_time = lambda: 100.0
        manager._solve_exposure = Mock(return_value=True)
        settings = CaptureSettings(self.path)
        exposures, progress = [], []

        def capture(*, filename, exposure_time):
            exposures.append(exposure_time)
            progress.append(dict(manager.sequence_progress))
            if len(exposures) == 1:
                settings.update({"exposure_seconds": 25, "frame_count": 2})
            Path(filename).write_bytes(b"jpg")
            return filename

        camera.capture_long_exposure = capture
        with TemporaryDirectory() as directory, patch.multiple(
            config, PIPELINED_WAIT_FOR_SETTLE=False, PIPELINED_FRAME_COUNT=3,
            FINAL_SEQUENCE_DIRECTORY=directory,
        ):
            manager.pipelined_capture_loop()
            self.assertEqual(exposures, [10.0, 10.0, 10.0])
            self.assertEqual([p["frames_saved"] for p in progress], [0, 1, 2])
            self.assertEqual(manager.sequence_progress,
                             {"exposure_seconds": 10.0, "frame_count": 3, "frames_saved": 3,
                              "running": False, "status": "completed"})

            manager.stop_event.clear()
            manager.is_tracking = True
            exposures.clear()
            manager.pipelined_capture_loop()
            self.assertEqual(exposures, [25.0, 25.0])
            self.assertEqual(manager.sequence_progress["frame_count"], 2)
        self.assertEqual(logger.finished[-1]["status"], "completed")
        self.assertEqual(len(logger.finished[-1]["final_images"]), 2)

    def test_single_frame_sequence_completes(self):
        manager, camera, _motor, logger = make_runtime_manager()
        manager.is_tracking = True
        manager._get_observation_time = lambda: 100.0
        manager._solve_exposure = Mock(side_effect=AssertionError("no correction after the last frame"))
        CaptureSettings(self.path).set_frame_count(1)
        camera.capture_long_exposure = Mock(side_effect=lambda *, filename, exposure_time: filename)
        with TemporaryDirectory() as directory, patch.multiple(
            config, PIPELINED_WAIT_FOR_SETTLE=True, PIPELINED_SKIP_FINAL_CORRECTION=True,
            FINAL_SEQUENCE_DIRECTORY=directory,
        ):
            manager.pipelined_capture_loop()
        self.assertEqual(camera.capture_long_exposure.call_count, 1)
        self.assertEqual(logger.finished[-1]["status"], "completed")
        self.assertTrue(manager.capture_completed)

    def test_failed_sequence_reports_its_status(self):
        manager, camera, _motor, _logger = make_runtime_manager()
        manager.is_tracking = True
        manager._get_observation_time = lambda: 100.0
        camera.capture_long_exposure = Mock(side_effect=["first.jpg", OSError("disk full")])
        manager._solve_exposure = Mock()
        with TemporaryDirectory() as directory, patch.multiple(
            config, PIPELINED_WAIT_FOR_SETTLE=False, PIPELINED_FRAME_COUNT=3,
            FINAL_SEQUENCE_DIRECTORY=directory,
        ):
            manager.pipelined_capture_loop()
        self.assertEqual(manager.sequence_progress["frames_saved"], 1)
        self.assertFalse(manager.sequence_progress["running"])
        self.assertEqual(manager.sequence_progress["status"], "final_capture_failed")


class CameraStreamReleaseTests(unittest.TestCase):
    def test_long_exposure_ends_the_preview_stream(self):
        camera = stateful_camera([])
        request = Mock()
        request.get_metadata.return_value = {"ExposureTime": 2_000_000}
        request.save.side_effect = lambda stream, path: Path(path).write_bytes(b"jpg")
        request.save_dng.side_effect = lambda path: Path(path).write_bytes(b"raw")
        camera.capture_request.return_value = request
        manager = CameraManager(camera_factory=lambda: camera)
        manager.camera, manager.initialized = camera, True
        manager._streaming = True
        with TemporaryDirectory() as directory:
            manager.capture_long_exposure(filename=str(Path(directory) / "a.jpg"),
                                          exposure_time=2)
        self.assertFalse(manager.is_streaming())
        # A stream client that was open stops instead of grabbing still frames.
        with patch.dict("sys.modules", {"cv2": Mock()}):
            self.assertEqual(list(manager.generate_frames()), [])
        camera.capture_array.assert_not_called()


class StatusTests(unittest.TestCase):
    def test_status_is_json_and_wraps_the_azimuth_error(self):
        manager, camera, motor, _logger = make_runtime_manager()
        motor.target_alt, motor.current_alt = 45.0, 44.9
        motor.target_az, motor.current_az = 0.1, 359.9
        camera.is_streaming = lambda: True
        status = json.loads(json.dumps(build_status(manager, camera, None)))
        self.assertEqual(status["state"], manager.state.get_state().name)
        self.assertAlmostEqual(status["pointing"]["error_alt"], 0.1)
        self.assertAlmostEqual(status["pointing"]["error_az"], 0.2)
        self.assertEqual(status["pointing"]["alt_tolerance"], config.IMU_TRACKING_PID["tolerance"])
        self.assertTrue(status["camera"]["streaming"])
        self.assertIsNone(status["sequence"])
        self.assertIsNone(status["settings"])

    def test_missing_or_bad_values_do_not_raise(self):
        manager, camera, motor, _logger = make_runtime_manager()
        motor.target_alt = math.nan
        motor.imu_feedback = None
        status = json.loads(json.dumps(build_status(manager, camera, None)))
        self.assertIsNone(status["pointing"]["error_alt"])
        self.assertFalse(status["imu"]["enabled"])
        self.assertFalse(status["camera"]["streaming"])

    def test_imu_counters_are_reported(self):
        manager, camera, motor, _logger = make_runtime_manager()
        motor.imu_feedback = Mock(fault=None, recovery_started=12.0, recovery_cause="jump",
                                  deadline_events=1, jump_events=2,
                                  recovery_successes=1, recovery_failures=0)
        imu = build_status(manager, camera, None)["imu"]
        self.assertEqual(imu, {"enabled": True, "fault": None, "recovering": True,
                               "recovery_cause": "jump", "deadline_events": 1,
                               "jump_events": 2, "recovery_successes": 1,
                               "recovery_failures": 0})

    def test_logger_snapshot_returns_copies_of_the_latest_events(self):
        logger = TrackingLogger()
        with TemporaryDirectory() as directory, patch.object(
            config, "TRACKING_LOG_DIRECTORY", directory
        ):
            self.assertFalse(logger.snapshot()["active"])
            logger.start_session({}, {}, "2026-12-28T00:00:00Z")
            for number in range(15):
                logger.record_event(f"event_{number}", "2026-12-28T00:00:00Z")
            logger.record_correction({"altitude_error": 0.01, "azimuth_error": -0.02})
            snapshot = logger.snapshot(10)
        self.assertEqual([e["name"] for e in snapshot["events"]],
                         [f"event_{n}" for n in range(5, 15)])
        self.assertEqual(snapshot["corrections"], 1)
        self.assertEqual(snapshot["last_correction"]["azimuth_error"], -0.02)
        snapshot["events"][0]["name"] = "changed"
        self.assertEqual(logger.snapshot(10)["events"][0]["name"], "event_5")


@unittest.skipUnless(HAS_FLASK, "Flask is not installed")
class WebRouteTests(ExposureSettingTestCase):
    def setUp(self):
        super().setUp()
        from services.web_server import create_streaming_app
        self.manager, self.camera, _motor, _logger = make_runtime_manager()
        self.camera.is_streaming = lambda: False
        self.camera.generate_frames = lambda: iter(())
        self.settings = CaptureSettings(self.path)
        app = create_streaming_app(self.camera, tracking=self.manager, settings=self.settings)
        self.client = app.test_client()
        self.create_streaming_app = create_streaming_app

    def test_dashboard_page_and_status(self):
        page = self.client.get("/ui")
        self.assertEqual(page.status_code, 200)
        self.assertIn("장노출 시간", page.get_data(as_text=True))
        self.assertIn("촬영 장수", page.get_data(as_text=True))
        status = self.client.get("/api/status")
        self.assertEqual(status.status_code, 200)
        self.assertEqual(status.headers["Cache-Control"], "no-store")
        self.assertEqual(status.get_json()["settings"]["exposure_seconds"], 10.0)

    def test_post_json_changes_the_exposure(self):
        response = self.client.post("/api/settings", json={"exposure_seconds": 15})
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json()["exposure_seconds"], 15.0)
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 15.0)
        self.assertEqual(self.client.get("/api/settings").get_json()["exposure_seconds"], 15.0)
        both = self.client.post("/api/settings", json={"exposure_seconds": 20, "frame_count": 12})
        self.assertEqual(both.status_code, 200)
        self.assertEqual((both.get_json()["frame_count"], both.get_json()["total_exposure_seconds"]),
                         (12, 240.0))
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 12)
        reset = self.client.post("/api/settings", json={"reset": True})
        self.assertEqual((reset.get_json()["exposure_seconds"], reset.get_json()["frame_count"]),
                         (10.0, 6))

    def test_bad_requests_are_refused_without_a_change(self):
        cases = [
            ({"json": {"exposure_seconds": 500}}, 400),
            ({"json": {"frame_count": 0}}, 400),
            ({"json": {"frame_count": 2.5}}, 400),
            ({"json": {"exposure_seconds": 20, "frame_count": 500}}, 400),
            ({"json": {"reset": True, "frame_count": 3}}, 400),
            ({"json": {"reset": False}}, 400),
            ({"json": {"gain": 4}}, 400),
            ({"json": {"exposure_seconds": "x"}}, 400),
            ({"json": {}}, 400),
            ({"json": [15]}, 400),
            ({"data": "exposure_seconds=15",
              "content_type": "application/x-www-form-urlencoded"}, 415),
            ({"data": "exposure_seconds=15", "content_type": "text/plain"}, 415),
        ]
        for kwargs, code in cases:
            with self.subTest(kwargs=kwargs):
                response = self.client.post("/api/settings", **kwargs)
                self.assertEqual(response.status_code, code)
                self.assertIn("error", response.get_json())
        self.assertEqual(config.PIPELINED_EXPOSURE_SECONDS, 10.0)
        self.assertEqual(config.PIPELINED_FRAME_COUNT, 6)
        self.assertFalse(self.path.exists())

    def test_stream_only_app_keeps_the_old_routes(self):
        client = self.create_streaming_app(self.camera).test_client()
        self.assertEqual(client.get("/health").get_json(),
                         {"status": "running", "streaming": False})
        self.assertEqual(client.get("/").status_code, 200)
        self.assertEqual(client.get("/ui").status_code, 404)


if __name__ == "__main__":
    unittest.main()
