import threading
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

import config
from managers.tracking_manager import TrackingManager
from tests.test_tracking_runtime import make_runtime_manager


class PipelinedCaptureTests(unittest.TestCase):
    def test_solves_previous_frame_during_next_exposure_and_skips_final(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager.is_tracking = True
        manager.target_ra, manager.target_dec = 1, 2
        manager._get_observation_time = lambda: 100.0
        manager.astronomy = Mock()
        manager.astronomy.radec_to_altaz.side_effect = [(30.1, 359.9), (30, 0)]
        motor.apply_position_offset = Mock()
        camera.capture_plate = Mock(side_effect=AssertionError("Extra plate photo"))
        exposure_two = threading.Event()
        corrected = threading.Event()
        paths, solved = [], []

        def solve(path):
            self.assertTrue(exposure_two.wait(2), "Solve must overlap exposure 2")
            solved.append(Path(path).name)
            return {"ra": 1.1, "dec": 2.1}

        manager.platesolver = Mock()
        manager.platesolver.solve.side_effect = solve
        motor.apply_position_offset.side_effect = lambda *args: corrected.set()

        def capture(*, filename, exposure_time):
            paths.append(filename)
            if len(paths) == 2:
                exposure_two.set()
                self.assertTrue(corrected.wait(2), "Correction should run during capture")
            if len(paths) == 3:
                self.assertEqual(len(solved), 1, "Last exposure must skip correction")
            Path(filename).write_bytes(b"test-image")
            return filename

        camera.capture_long_exposure = capture
        with TemporaryDirectory() as directory, patch.multiple(
            config, PIPELINED_WAIT_FOR_SETTLE=False, PIPELINED_FRAME_COUNT=3,
            PIPELINED_EXPOSURE_SECONDS=110,
            PIPELINED_SKIP_FINAL_CORRECTION=True, FINAL_SEQUENCE_DIRECTORY=directory,
        ):
            manager.pipelined_capture_loop()
            self.assertEqual(len(list(Path(directory).glob("*.jpg"))), 3)
        self.assertEqual(len(solved), 1)
        self.assertTrue(solved[0].endswith("_001.jpg"))
        self.assertAlmostEqual(motor.apply_position_offset.call_args.args[0], 0.1)
        self.assertAlmostEqual(motor.apply_position_offset.call_args.args[1], -0.1)
        self.assertEqual(logger.finished[-1]["final_images"], paths)
        self.assertTrue(manager.capture_completed)
        camera.capture_plate.assert_not_called()

    def test_capture_failure_preserves_already_saved_paths_and_prevents_success_exit(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager.is_tracking = True
        manager._get_observation_time = lambda: 100.0
        camera.capture_long_exposure = Mock(side_effect=["first.jpg", OSError("disk full")])
        manager._solve_exposure = Mock()
        with TemporaryDirectory() as directory, patch.multiple(
            config, PIPELINED_WAIT_FOR_SETTLE=False, PIPELINED_FRAME_COUNT=3,
            FINAL_SEQUENCE_DIRECTORY=directory,
        ):
            manager.pipelined_capture_loop()
        self.assertEqual(logger.finished[-1]["status"], "final_capture_failed")
        self.assertEqual(logger.finished[-1]["final_images"], ["first.jpg"])
        self.assertFalse(manager.capture_completed)
        self.assertTrue(manager.stop_event.is_set())
        self.assertEqual(motor.stop_count, 1)

    def test_cancel_during_solve_does_not_apply_late_result(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager.platesolver = Mock()
        def solve(path):
            manager.stop_event.set()
            return {"ra": 1, "dec": 2}
        manager.platesolver.solve.side_effect = solve
        motor.apply_position_offset = Mock()
        manager._solve_exposure(("first.jpg", 100, 1))
        motor.apply_position_offset.assert_not_called()


class SettledCaptureTests(unittest.TestCase):
    def test_waits_between_six_exposures(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager._get_observation_time = lambda: 100.0
        order = []

        manager.target_ra, manager.target_dec = 1, 2
        manager.astronomy = Mock()
        manager.astronomy.radec_to_altaz.return_value = (40.0, 100.0)

        def capture(*, filename, exposure_time):
            order.append(("photo", exposure_time))
            Path(filename).write_bytes(b"test-image")
            order.append("saved")
            return filename

        def solve(path):
            self.assertTrue(Path(path).is_file())
            order.append("solve")
            return {"ra": 1, "dec": 2}

        manager.platesolver = Mock()
        manager.platesolver.solve.side_effect = solve
        motor.apply_position_offset = Mock(side_effect=lambda *args: order.append("correct"))
        manager._wait_for_capture_settle = Mock(side_effect=lambda *args: order.append(("settle", args)) or True)
        camera.capture_long_exposure = capture
        with TemporaryDirectory() as directory, patch.object(config, "FINAL_SEQUENCE_DIRECTORY", directory):
            manager.pipelined_capture_loop()
        exposure = [("photo", 10.0), "saved"]
        correction = ["solve", "correct", ("settle", (30.0, 5))]
        self.assertEqual(order, (exposure + correction) * 5 + exposure)
        self.assertTrue(manager.capture_completed)
        self.assertEqual(motor.stop_count, 1)
        saved_paths = logger.finished[-1]["final_images"]
        self.assertEqual(len(saved_paths), 6)
        self.assertEqual([call.args[0] for call in manager.platesolver.solve.call_args_list],
                         saved_paths[:-1])

    def test_solver_failure_skips_only_that_correction(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager._get_observation_time = lambda: 100.0
        camera.capture_long_exposure = Mock(side_effect=lambda *, filename, exposure_time: filename)
        manager._solve_exposure = Mock(side_effect=[True, False, True, True, True])
        manager._wait_for_capture_settle = Mock(return_value=True)
        with TemporaryDirectory() as directory, patch.object(config, "FINAL_SEQUENCE_DIRECTORY", directory):
            manager.pipelined_capture_loop()
        self.assertEqual(camera.capture_long_exposure.call_count, 6)
        self.assertEqual(manager._wait_for_capture_settle.call_count, 5)
        self.assertTrue(manager.capture_completed)
        self.assertEqual(logger.finished[-1]["status"], "completed")
        self.assertEqual(len(logger.finished[-1]["final_images"]), 6)
        skipped = [event["details"] for event in logger.events
                   if event.get("name") == "inter_exposure_correction_skipped"]
        self.assertEqual([event["after_frame"] for event in skipped], [2])
        self.assertEqual(motor.stop_count, 1)

    def test_consecutive_solver_failures_stop_after_the_configured_count(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager.is_tracking = True
        manager._get_observation_time = lambda: 100.0
        manager.platesolver = Mock()
        manager.platesolver.solve.return_value = None
        camera.capture_long_exposure = Mock(side_effect=lambda *, filename, exposure_time: filename)
        manager._wait_for_capture_settle = Mock(return_value=True)
        with TemporaryDirectory() as directory, patch.multiple(
            config, FINAL_SEQUENCE_DIRECTORY=directory, MAX_CONSECUTIVE_CORRECTION_FAILURES=3,
        ):
            manager.pipelined_capture_loop()
        # Frames 1 and 2 fail to solve and are kept; the third failure stops
        # the session before a fourth exposure starts.
        self.assertEqual(camera.capture_long_exposure.call_count, 3)
        self.assertEqual(manager.platesolver.solve.call_count, 3)
        self.assertEqual(manager._wait_for_capture_settle.call_count, 2)
        self.assertFalse(manager.capture_completed)
        self.assertEqual(logger.finished[-1]["status"], "correction_failures")
        self.assertEqual(len(logger.finished[-1]["final_images"]), 3)

    def test_settle_timeout_continues_with_next_frame(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager._get_observation_time = lambda: 100.0
        camera.capture_long_exposure = Mock(side_effect=lambda *, filename, exposure_time: filename)
        manager._solve_exposure = Mock(return_value=True)
        manager._wait_for_capture_settle = Mock(side_effect=[False, True, True, True, True])
        with TemporaryDirectory() as directory, patch.object(config, "FINAL_SEQUENCE_DIRECTORY", directory):
            manager.pipelined_capture_loop()
        self.assertTrue(manager.capture_completed)
        self.assertEqual(logger.finished[-1]["status"], "completed")
        self.assertEqual(len(logger.finished[-1]["final_images"]), 6)
        self.assertEqual(camera.capture_long_exposure.call_count, 6)
        self.assertEqual(manager._solve_exposure.call_count, 5)
        settle = [event["details"] for event in logger.events if event.get("name") == "inter_exposure_settle"]
        self.assertEqual([(event["after_frame"], event["settled"]) for event in settle],
                         [(1, False), (2, True), (3, True), (4, True), (5, True)])
        self.assertEqual(motor.stop_count, 1)

    def test_stopping_during_settle_does_not_start_next_frame(self):
        manager, camera, motor, logger = make_runtime_manager()
        manager._get_observation_time = lambda: 100.0
        camera.capture_long_exposure = Mock(return_value="first.jpg")
        manager._solve_exposure = Mock(return_value=True)

        def cancel(*args):
            manager.stop_event.set()
            return False

        manager._wait_for_capture_settle = Mock(side_effect=cancel)
        with TemporaryDirectory() as directory, patch.object(config, "FINAL_SEQUENCE_DIRECTORY", directory):
            manager.pipelined_capture_loop()
        camera.capture_long_exposure.assert_called_once()
        self.assertFalse(manager.capture_completed)
        self.assertEqual(logger.finished[-1]["status"], "capture_cancelled")
        self.assertEqual(logger.finished[-1]["final_images"], ["first.jpg"])

    def test_settle_requires_consecutive_valid_samples_on_both_axes(self):
        manager, motor_camera, motor, logger = make_runtime_manager()
        motor.current_alt, motor.current_az = 40.0, 359.99
        result = []
        waiter = threading.Thread(target=lambda: result.append(manager._wait_for_capture_settle(2.0, 5)))
        waiter.start()
        try:
            self.assertTrue(manager._capture_settling.wait(1))
            for _ in range(4):
                manager._record_capture_settle_sample(40.0, 0.01)
            self.assertEqual(manager._capture_settle_streak, 4)
            manager._record_capture_settle_sample(40.0, 0.1)
            self.assertEqual(manager._capture_settle_streak, 0)
            manager._record_capture_settle_sample(40.0, 0.01)
            manager._record_capture_settle_sample(40.0, 0.01, fresh=False)
            self.assertEqual(manager._capture_settle_streak, 0)
            for _ in range(5):
                manager._record_capture_settle_sample(40.0, 0.01)
            waiter.join(1)
            self.assertEqual(result, [True])
        finally:
            manager.stop_event.set()
            waiter.join(2)


class BiasedMotor:
    """Position estimate = fixed true pointing + bias; an offset moves the bias."""

    def __init__(self, true_alt, true_az, bias_alt=0.0, bias_az=0.0):
        self.true_alt, self.true_az = true_alt, true_az
        self.bias_alt, self.bias_az = bias_alt, bias_az
        self.stop_count = 0

    @property
    def current_alt(self):
        return self.true_alt + self.bias_alt

    @property
    def current_az(self):
        return (self.true_az + self.bias_az) % 360.0

    def apply_position_offset(self, alt, az):
        self.bias_alt += alt
        self.bias_az += az

    def stop(self):
        self.stop_count += 1


def biased_manager(true_alt, true_az, bias_alt, bias_az, target=(30.0, 200.0)):
    manager, camera, _motor, logger = make_runtime_manager()
    motor = BiasedMotor(true_alt, true_az, bias_alt, bias_az)
    manager.motor = motor
    manager.target_ra, manager.target_dec = 1, 2
    manager.platesolver = Mock()
    manager.platesolver.solve.return_value = {"ra": 1.5, "dec": 2.5}
    manager.astronomy = Mock()
    # The solver measures the true pointing; the tracking target is fixed.
    manager.astronomy.radec_to_altaz.side_effect = (
        lambda *, ra, dec, observation_time:
        (motor.true_alt, motor.true_az) if ra == 1.5 else target)
    return manager, camera, motor, logger


class EstimateBiasCorrectionTests(unittest.TestCase):
    def record(self, manager, count, target=(30.0, 200.0)):
        for _ in range(count):
            manager._record_exposure_sample(*target)

    def test_correction_removes_only_the_estimate_bias(self):
        # True pointing 0.1 deg below target; the estimate already showed
        # 0.08 deg of it, so only 0.02 deg is bias. Applying the whole plate
        # error (the earlier formula) would leave the estimate 0.08 deg off.
        manager, _camera, motor, logger = biased_manager(29.9, 200.05, 0.02, -0.03)
        manager._set_exposure_sampling(True)
        self.record(manager, 20)
        samples = manager._set_exposure_sampling(False)
        estimate = manager._exposure_estimate_error(samples, 0.0, None, 10.0)
        self.assertTrue(manager._solve_exposure(("frame.jpg", 100.0, 1, estimate)))
        self.assertAlmostEqual(motor.bias_alt, 0.0)
        self.assertAlmostEqual(motor.bias_az, 0.0)
        correction = logger.events[-1]["correction"]
        self.assertAlmostEqual(correction["altitude_error"], 0.1)
        self.assertAlmostEqual(correction["altitude_estimate_shift"], -0.02)
        self.assertEqual(correction["estimate_samples"], 20)

    def test_shift_applied_during_the_exposure_is_accounted_for(self):
        # Without settle waits, the previous frame's correction can land while
        # this frame is open. Samples are kept net of the manager's own shifts.
        manager, _camera, motor, _logger = biased_manager(29.9, 200.0, 0.02, 0.01)
        manager._set_exposure_sampling(True)
        self.record(manager, 10)
        with manager._exposure_sample_lock:
            motor.apply_position_offset(0.03, -0.01)
            manager._applied_offset = (0.03, -0.01)
        self.record(manager, 10)
        estimate = manager._exposure_estimate_error(
            manager._set_exposure_sampling(False), 0.0, None, 10.0)
        manager._solve_exposure(("frame.jpg", 100.0, 2, estimate))
        self.assertAlmostEqual(motor.bias_alt, 0.0)
        self.assertAlmostEqual(motor.bias_az, 0.0)

    def test_without_samples_the_plate_error_is_applied_as_before(self):
        manager, _camera, motor, _logger = biased_manager(29.9, 200.0, 0.02, 0.0)
        manager._solve_exposure(("frame.jpg", 100.0, 1))
        self.assertAlmostEqual(motor.bias_alt, 0.02 - 0.1)

    def test_estimate_error_uses_samples_inside_the_sensor_exposure(self):
        # Exposure ended 2 s before the call returned (midpoint age 7 s, 10 s
        # long), so it ran from monotonic 8 to 18; the rest is hold time.
        estimate = TrackingManager._exposure_estimate_error
        samples = [(t, 1.0 if t < 8 or t > 18 else 0.0, 0.5) for t in range(0, 21)]
        self.assertEqual(estimate(samples, 20.0, 7.0, 10.0), (0.0, 0.5, 11))
        # No sample inside the window: fall back to every hold sample.
        self.assertEqual(estimate(samples[:5], 20.0, 7.0, 10.0), (1.0, 0.5, 5))
        self.assertIsNone(estimate([], 20.0, 7.0, 10.0))

    def test_samples_are_collected_only_while_a_frame_is_open(self):
        manager, _camera, _motor, _logger = biased_manager(30.0, 200.0, 0.0, 0.0)
        self.record(manager, 3)
        manager._set_exposure_sampling(True)
        self.record(manager, 2)
        self.assertEqual(len(manager._set_exposure_sampling(False)), 2)
        self.record(manager, 3)
        self.assertIsNone(manager._set_exposure_sampling(False))

    def test_sequence_uses_samples_taken_during_each_exposure(self):
        manager, camera, motor, logger = biased_manager(29.9, 200.0, 0.02, 0.0)
        manager._get_observation_time = lambda: 100.0
        manager._wait_for_capture_settle = Mock(return_value=True)

        def capture(*, filename, exposure_time):
            # Stand-in for the tracking loop running while the shutter is open.
            self.record(manager, 5)
            return filename

        camera.capture_long_exposure = capture
        with TemporaryDirectory() as directory, patch.multiple(
            config, FINAL_SEQUENCE_DIRECTORY=directory, PIPELINED_FRAME_COUNT=2,
        ):
            manager.pipelined_capture_loop()
        self.assertEqual(logger.finished[-1]["status"], "completed")
        self.assertAlmostEqual(motor.bias_alt, 0.0)
        corrections = [event["correction"] for event in logger.events if "correction" in event]
        self.assertEqual([c["estimate_samples"] for c in corrections], [5])

    def test_tracking_loop_records_a_sample_while_a_frame_is_open(self):
        manager, _camera, motor, _logger = biased_manager(40.0, 200.0, 0.01, 0.0,
                                                          target=(40.0, 200.0))
        manager._get_observation_time = lambda: 100.0
        motor.imu_feedback = None
        motor.set_target = Mock()
        motor.update = Mock(side_effect=manager.stop_event.set)
        manager._set_exposure_sampling(True)
        manager.tracking_loop()
        samples = manager._set_exposure_sampling(False)
        self.assertEqual(len(samples), 1)
        self.assertAlmostEqual(samples[0][1], 0.01)


if __name__ == "__main__":
    unittest.main()
