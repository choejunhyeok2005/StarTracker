import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
from unittest.mock import Mock, call

from camera.camera_manager import CameraManager


def stateful_camera(events):
    """Mock camera whose `started` follows start()/stop(), logging each call."""
    camera = Mock()
    camera.started = True

    def start():
        events.append("start")
        camera.started = True

    def stop():
        events.append("stop")
        camera.started = False

    camera.start.side_effect = start
    camera.stop.side_effect = stop
    return camera


class LongExposureCameraTests(unittest.TestCase):
    def test_same_exposure_configures_once_and_restarts_sensor_per_frame(self):
        events = []
        camera = stateful_camera(events)
        requests = []
        def capture():
            events.append("capture")
            request = Mock()
            request.get_metadata.return_value = {"ExposureTime": 110_000_000}
            request.save.side_effect = lambda stream, path: Path(path).write_bytes(b"jpg")
            request.save_dng.side_effect = lambda path: Path(path).write_bytes(b"raw")
            requests.append(request)
            return request
        camera.capture_request.side_effect = capture
        manager = CameraManager(camera_factory=lambda: camera)
        manager.camera, manager.initialized = camera, True
        with TemporaryDirectory() as directory:
            for number in range(3):
                manager.capture_long_exposure(
                    filename=str(Path(directory) / f"{number}.jpg"), exposure_time=110,
                )
            self.assertEqual(len(list(Path(directory).glob("*.jpg"))), 3)
            self.assertEqual(len(list(Path(directory).glob("*.dng"))), 3)
        camera.configure.assert_called_once()
        # The stream left running by an earlier capture is stopped first. Each
        # frame then comes from a sensor started for it, which is stopped again
        # once the frame is saved, so no frame can begin before its own call.
        self.assertEqual(events, ["stop"] + ["start", "capture", "stop"] * 3)
        self.assertFalse(camera.started)
        self.assertEqual(camera.capture_request.call_count, 3)
        camera.capture_file.assert_not_called()
        for request in requests:
            request.save.assert_called_once()
            request.save_dng.assert_called_once()
            request.release.assert_called_once()
            jpg = Path(request.save.call_args.args[1])
            self.assertEqual(Path(request.save_dng.call_args.args[0]), jpg.with_suffix(".dng"))
        self.assertEqual(manager.last_exposure_metadata, {"ExposureTime": 110_000_000})
        settings = camera.create_still_configuration.call_args.kwargs
        self.assertEqual(settings["raw"], {})
        self.assertFalse(settings["queue"])
        self.assertEqual(settings["controls"]["ExposureTime"], 110_000_000)
        self.assertEqual(settings["controls"]["FrameDurationLimits"],
                         (110_000_000, 110_000_000))


    def test_save_failure_releases_frame_and_propagates(self):
        for method in ("save", "save_dng"):
            with self.subTest(method=method), TemporaryDirectory() as directory:
                camera = Mock()
                request = camera.capture_request.return_value
                getattr(request, method).side_effect = OSError("disk full")
                manager = CameraManager()
                manager.camera, manager.initialized = camera, True
                with self.assertRaisesRegex(OSError, "disk full"):
                    manager.capture_long_exposure(str(Path(directory) / "frame.jpg"), 1)
                request.release.assert_called_once()
                # The sensor started for this frame is stopped even on failure.
                self.assertEqual(camera.mock_calls[-1], call.stop())

    def test_midpoint_age_is_measured_after_the_sensor_stops(self):
        import time
        from unittest.mock import patch
        events = []
        camera = stateful_camera(events)
        def capture():
            events.append("capture")
            request = Mock()
            request.get_metadata.return_value = {
                "ExposureTime": 10_000_000, "SensorTimestamp": 1_000_000_000_000,
            }
            return request
        camera.capture_request.side_effect = capture
        manager = CameraManager()
        manager.camera, manager.initialized = camera, True
        def clock(clock_id):
            events.append("clock")
            return 1_002_000_000_000
        with TemporaryDirectory() as directory, \
                patch.object(time, "CLOCK_BOOTTIME", 7, create=True), \
                patch.object(time, "clock_gettime_ns", side_effect=clock, create=True):
            manager.capture_long_exposure(str(Path(directory) / "frame.jpg"), 10)
        # Reading the clock after stop() keeps the age exact: it is measured at
        # the moment the caller reads its own observation time.
        self.assertEqual(events, ["stop", "start", "capture", "stop", "clock"])
        self.assertAlmostEqual(manager.last_exposure_midpoint_age_seconds, 2.0 + 5.0)

    def test_plate_capture_saves_same_frame_raw(self):
        from unittest.mock import patch
        camera = Mock()
        manager = CameraManager()
        manager.camera, manager.initialized = camera, True
        with TemporaryDirectory() as directory, patch("camera.camera_manager.time.sleep"):
            path = str(Path(directory) / "plate.jpg")
            self.assertEqual(manager.capture_plate(path), path)
            request = camera.capture_request.return_value
            request.save.assert_called_once_with("main", path)
            request.save_dng.assert_called_once_with(str(Path(path).with_suffix(".dng")))
            request.release.assert_called_once()
            self.assertEqual(camera.create_still_configuration.call_args.kwargs["raw"], {})

    def test_plate_capture_applies_exposure_and_discards_stale_frames(self):
        import config
        camera = Mock()
        expected = int(config.PLATE_EXPOSURE_SECONDS * 1_000_000)
        exposures = [66_666, 66_666, expected - 200]
        requests = []
        def capture():
            request = Mock()
            request.get_metadata.return_value = {"ExposureTime": exposures[len(requests)]}
            requests.append(request)
            return request
        camera.capture_request.side_effect = capture
        manager = CameraManager()
        manager.camera, manager.initialized = camera, True
        with TemporaryDirectory() as directory:
            path = str(Path(directory) / "plate.jpg")
            manager.capture_plate(path)
        self.assertEqual(len(requests), 3)
        for request in requests:
            request.release.assert_called_once()
        requests[0].save.assert_not_called()
        requests[1].save_dng.assert_not_called()
        requests[2].save.assert_called_once_with("main", path)
        settings = camera.create_still_configuration.call_args.kwargs
        self.assertFalse(settings["queue"])
        self.assertEqual(settings["controls"]["ExposureTime"], expected)
        self.assertEqual(settings["controls"]["FrameDurationLimits"], (expected, expected))
        self.assertFalse(settings["controls"]["AeEnable"])
        camera.set_controls.assert_not_called()

    def test_plate_capture_times_out_when_exposure_never_matches(self):
        from unittest.mock import patch
        camera = Mock()
        camera.capture_request.return_value.get_metadata.return_value = {"ExposureTime": 66_666}
        manager = CameraManager()
        manager.camera, manager.initialized = camera, True
        clock = iter(range(0, 10_000, 20))
        with TemporaryDirectory() as directory, \
                patch("camera.camera_manager.time.monotonic", side_effect=lambda: next(clock)):
            with self.assertRaises(TimeoutError):
                manager.capture_plate(str(Path(directory) / "plate.jpg"))
        camera.capture_request.return_value.save.assert_not_called()


if __name__ == "__main__":
    unittest.main()
