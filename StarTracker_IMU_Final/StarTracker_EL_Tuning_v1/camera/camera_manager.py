"""
camera/camera_manager.py

Raspberry Pi HQ Camera Manager

담당 기능:
- 카메라 초기화
- Plate Solving용 이미지 촬영
- 최종 장노출 촬영
- 카메라 자원 종료
"""

import threading
import time
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Optional


import config


class CameraManager:
    """Raspberry Pi HQ Camera의 촬영 작업을 관리한다."""

    def __init__(
        self,
        camera_factory: Optional[Callable[[], Any]] = None,
    ):

        self.camera: Optional[Any] = None
        self._camera_factory = camera_factory
        self.initialized = False

        # 두 스레드가 카메라를 동시에 사용하는 것을 방지
        self._camera_lock = threading.Lock()

        # 스트리밍 상태 플래그
        self._streaming = False
        self._long_exposure_settings = None
        self.last_exposure_metadata = None

    # ==================================================
    # Initialize
    # ==================================================

    def initialize(self) -> None:
        """카메라를 생성하고 Plate Solving 촬영 설정으로 시작한다."""

        with self._camera_lock:

            if self.initialized:
                return

            if self._camera_factory is None:
                try:
                    from picamera2 import Picamera2
                except ImportError as error:
                    raise RuntimeError(
                        "Picamera2 is required on the Raspberry Pi."
                    ) from error

                camera_factory = Picamera2
            else:
                camera_factory = self._camera_factory

            self.camera = camera_factory()

            plate_config = self.camera.create_still_configuration(
                main={
                    "size": (
                        config.CAMERA_IMAGE_WIDTH,
                        config.CAMERA_IMAGE_HEIGHT,
                    ),
                    "format": config.CAMERA_FORMAT,
                },
                raw={},
                buffer_count=2,
            )

            self.camera.configure(plate_config)
            self.camera.start()

            time.sleep(config.CAMERA_WARMUP_SECONDS)

            self.initialized = True

            print("[Camera] Ready")

    # ==================================================
    # Streaming (MJPEG Web Feed)
    # ==================================================

    def start_streaming(self) -> None:
        """Preview 설정으로 스트리밍을 시작한다."""

        with self._camera_lock:
            self._long_exposure_settings = None

            if self._streaming:
                return

            self._ensure_camera()

            # 기존 설정을 중지하고 스트리밍 설정으로 변경
            try:
                if self.camera.started:
                    self.camera.stop()
            except Exception as error:
                print(f"[Camera] Stop warning before streaming: {error}")

            # 스트리밍용 preview 설정
            stream_config = self.camera.create_preview_configuration(
                main={
                    "size": config.STREAMING_RESOLUTION,
                    "format": config.CAMERA_FORMAT,
                },
            )

            self.camera.configure(stream_config)
            self.camera.set_controls({"AeEnable": True})
            self.camera.start()

            time.sleep(config.CAMERA_WARMUP_SECONDS)

            self._streaming = True

            print("[Camera] Streaming started")

    def stop_streaming(self) -> None:
        """스트리밍을 중지한다."""

        with self._camera_lock:

            if not self._streaming or self.camera is None:
                return

            try:
                if self.camera.started:
                    self.camera.stop()
            except Exception as error:
                print(f"[Camera] Streaming stop warning: {error}")

            self._streaming = False

            print("[Camera] Streaming stopped")

    def is_streaming(self) -> bool:
        """True while the preview stream owns the camera."""

        return bool(self._streaming)

    def _release_stream_locked(self) -> None:
        """A capture is taking the camera: end the preview stream first.

        Called with _camera_lock held. Without this, an open MJPEG client keeps
        calling capture_array() on a camera configured (or stopped) for a
        still, competing with the capture for the lock.
        """

        if self._streaming:
            self._streaming = False
            print("[Camera] Streaming stopped for capture")

    def generate_frames(self):
        """Flask MJPEG 스트림용 제너레이터."""
        import cv2

        if not self._streaming:
            print("[Camera] Frame generation called but streaming not started", file=sys.stderr)
            return

        consecutive_errors = 0
        max_consecutive_errors = 5

        while self._streaming:
            try:
                with self._camera_lock:
                    if self.camera is None or not self._streaming:
                        break

                    frame = self.camera.capture_array()

                if frame is None:
                    consecutive_errors += 1
                    if consecutive_errors >= max_consecutive_errors:
                        print(f"[Camera] Frame generation error: null frame after {consecutive_errors} attempts", file=sys.stderr)
                        break
                    continue

                ret, buf = cv2.imencode(".jpg", frame, [
                    cv2.IMWRITE_JPEG_QUALITY,
                    config.STREAMING_JPEG_QUALITY
                ])

                if not ret:
                    consecutive_errors += 1
                    if consecutive_errors >= max_consecutive_errors:
                        print(f"[Camera] JPEG encoding error after {consecutive_errors} attempts", file=sys.stderr)
                        break
                    continue

                consecutive_errors = 0  # Reset on success
                
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n\r\n"
                    + buf.tobytes()
                    + b"\r\n"
                )

            except Exception as error:
                consecutive_errors += 1
                print(f"[Camera] Frame generation error ({consecutive_errors}/{max_consecutive_errors}): {error}", file=sys.stderr)
                if consecutive_errors >= max_consecutive_errors:
                    break
                time.sleep(0.1)

    # ==================================================
    # Plate Solving Capture
    # ==================================================

    def capture_plate(
        self,
        filename: Optional[str] = None,
    ) -> str:
        """Plate Solving에 사용할 이미지를 촬영한다."""

        self._require_initialized()

        if filename is None:
            filename = config.PLATE_IMAGE_PATH

        filepath = Path(filename)
        filepath.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        with self._camera_lock:
            # 스트리밍 설정이 적용되어 있으면 Plate Solving 설정으로 변경
            self._release_stream_locked()
            self._long_exposure_settings = None
            try:
                if self.camera.started:
                    self.camera.stop()
            except Exception:
                pass
            
            # Plate Solving 설정으로 변경 (streaming 상태와 무관하게 항상 실행)
            # 노출을 configure 단계에서 넣어 첫 프레임부터 적용되게 하고,
            # FrameDurationLimits가 없으면 기본 프레임 길이(~1/15 s)로 노출이 잘린다.
            exposure_microseconds = int(config.PLATE_EXPOSURE_SECONDS * 1_000_000)
            controls = {
                "AeEnable": False,
                "ExposureTime": exposure_microseconds,
                "AnalogueGain": config.PLATE_ANALOGUE_GAIN,
                "FrameDurationLimits": (exposure_microseconds, exposure_microseconds),
            }
            plate_config = self.camera.create_still_configuration(
                main={
                    "size": (
                        config.CAMERA_IMAGE_WIDTH,
                        config.CAMERA_IMAGE_HEIGHT,
                    ),
                    "format": config.CAMERA_FORMAT,
                },
                raw={},
                buffer_count=2,
                queue=False,
                controls=controls,
            )
            self.camera.configure(plate_config)
            self.camera.start()

            self._capture_with_raw(filepath, expected_exposure_us=exposure_microseconds)

        print(f"[Camera] Plate image saved: {filepath}")

        return str(filepath)

    # ==================================================
    # Field-Rotation-Safe Capture Sequence
    # ==================================================

    def capture_sequence(
        self,
        directory: Optional[str] = None,
        frame_count: Optional[int] = None,
        exposure_time: Optional[float] = None,
        frame_interval_seconds: Optional[float] = None,
        after_frame: Optional[Callable[[int, str], None]] = None,
        cancel_event=None,
    ) -> list[str]:
        """Capture short subframes, stopping cleanly between frames."""

        if directory is None:
            directory = config.FINAL_SEQUENCE_DIRECTORY
        if frame_count is None:
            frame_count = config.FINAL_FRAME_COUNT
        if exposure_time is None:
            exposure_time = config.FINAL_SUBEXPOSURE_SECONDS
        if frame_interval_seconds is None:
            frame_interval_seconds = config.FINAL_FRAME_INTERVAL_SECONDS

        frame_count = int(frame_count)
        exposure_time = float(exposure_time)
        frame_interval_seconds = float(frame_interval_seconds)

        if frame_count <= 0:
            raise ValueError("frame_count must be greater than zero.")
        if exposure_time <= 0:
            raise ValueError("exposure_time must be greater than zero.")
        if frame_interval_seconds < 0:
            raise ValueError(
                "frame_interval_seconds must be zero or greater."
            )

        if cancel_event is not None and cancel_event.is_set():
            return []

        output_directory = Path(directory)
        output_directory.mkdir(parents=True, exist_ok=True)
        sequence_id = datetime.now(timezone.utc).strftime(
            "%Y%m%dT%H%M%S_%fZ"
        )
        completed_paths = []

        for frame_number in range(1, frame_count + 1):
            if cancel_event is not None and cancel_event.is_set():
                break

            filepath = output_directory / (
                f"final_{sequence_id}_{frame_number:03d}.jpg"
            )
            captured_path = self.capture_long_exposure(
                filename=str(filepath),
                exposure_time=exposure_time,
            )
            completed_paths.append(captured_path)

            if frame_number < frame_count and after_frame is not None:
                after_frame(frame_number, captured_path)

            if (
                frame_number < frame_count
                and frame_interval_seconds > 0
            ):
                if cancel_event is not None:
                    if cancel_event.wait(frame_interval_seconds):
                        break
                else:
                    time.sleep(frame_interval_seconds)

        return completed_paths

    # ==================================================
    # Long Exposure Capture
    # ==================================================

    def capture_long_exposure(
        self,
        filename: Optional[str] = None,
        exposure_time: Optional[float] = None,
    ) -> str:
        """최종 결과용 장노출 이미지를 촬영한다."""

        self._require_initialized()

        if filename is None:
            filename = config.FINAL_IMAGE_PATH

        if exposure_time is None:
            exposure_time = config.LONG_EXPOSURE_SECONDS

        if exposure_time <= 0:
            raise ValueError(
                "exposure_time must be greater than zero."
            )

        filepath = Path(filename)
        filepath.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        exposure_microseconds = int(
            exposure_time * 1_000_000
        )

        with self._camera_lock:
            self._release_stream_locked()
            settings = (exposure_microseconds, config.LONG_EXPOSURE_ANALOGUE_GAIN)
            # A running sensor is part-way through a frame that began before
            # this call. Stop it so the saved frame is a fresh one (see below).
            if self.camera.started:
                self.camera.stop()
            if self._long_exposure_settings != settings:
                controls = {
                    "AeEnable": False,
                    "ExposureTime": exposure_microseconds,
                    "AnalogueGain": config.LONG_EXPOSURE_ANALOGUE_GAIN,
                    "FrameDurationLimits": (exposure_microseconds, exposure_microseconds),
                }
                plate_config = self.camera.create_still_configuration(
                    main={"size": (config.CAMERA_IMAGE_WIDTH, config.CAMERA_IMAGE_HEIGHT),
                          "format": config.CAMERA_FORMAT},
                    raw={}, buffer_count=2, queue=False, controls=controls,
                )
                self.camera.configure(plate_config)
                self._long_exposure_settings = settings

            print(
                "[Camera] Long exposure started: "
                f"{exposure_time:.1f} sec"
            )

            # Start the sensor for every exposure: its first frame begins after
            # this call, i.e. after the caller's exposure hold, so a correction
            # move made before the call cannot land in the saved frame. The
            # sensor is stopped again once the frame is saved, before the
            # midpoint age below is measured.
            self.camera.start()
            try:
                # 노출과 JPG/DNG 저장이 끝날 때까지 대기
                self.last_exposure_metadata = self._capture_with_raw(
                    filepath, expected_exposure_us=exposure_microseconds,
                )
            finally:
                try:
                    self.camera.stop()
                except Exception as error:
                    print(f"[Camera] Stop warning after exposure: {error}")
            metadata = self.last_exposure_metadata or {}
            # SensorTimestamp is exposure-end time on CLOCK_BOOTTIME.
            # Store the midpoint's age so the manager can use GNSS UTC.
            self.last_exposure_midpoint_age_seconds = None
            if "SensorTimestamp" in metadata and "ExposureTime" in metadata:
                clock_id = getattr(time, "CLOCK_BOOTTIME", None)
                now_ns = (time.clock_gettime_ns(clock_id) if clock_id is not None
                          else time.monotonic_ns())
                self.last_exposure_midpoint_age_seconds = (
                    (now_ns - metadata["SensorTimestamp"]) / 1_000_000_000
                    + metadata["ExposureTime"] / 2_000_000
                )

        print(f"[Camera] Final image saved: {filepath}")

        return str(filepath)

    # ==================================================
    # Stop
    # ==================================================

    def stop(self) -> None:
        """카메라를 안전하게 정지한다."""

        with self._camera_lock:
            self._long_exposure_settings = None
            self._streaming = False

            if self.camera is None:
                return

            try:
                if self.camera.started:
                    self.camera.stop()

            except Exception as error:
                print(f"[Camera] Stop warning: {error}")

            finally:
                try:
                    self.camera.close()
                except Exception:
                    pass

                self.camera = None
                self.initialized = False

        print("[Camera] Stopped")

    # ==================================================
    # Internal Validation
    # ==================================================

    def _capture_with_raw(
        self,
        filepath: Path,
        expected_exposure_us: Optional[int] = None,
    ) -> dict:
        """Save the processed image and sensor DNG from one completed frame.

        With expected_exposure_us, frames whose metadata ExposureTime differs
        by more than CAMERA_EXPOSURE_RELATIVE_TOLERANCE (stale frames from the
        previous settings) are discarded until a matching frame arrives or the
        deadline passes. The caller holds _camera_lock. Always release every
        request, including when a save fails, so camera buffers stay free.
        """
        deadline = None
        tolerance_us = 0
        if expected_exposure_us is not None:
            tolerance_us = max(
                1000,
                expected_exposure_us * config.CAMERA_EXPOSURE_RELATIVE_TOLERANCE,
            )
            deadline = (
                time.monotonic()
                + 3 * expected_exposure_us / 1_000_000
                + config.CAMERA_CAPTURE_TIMEOUT_MARGIN_SECONDS
            )

        discarded = 0
        while True:
            request = self.camera.capture_request()
            try:
                metadata = request.get_metadata()
                actual_us = (
                    metadata.get("ExposureTime")
                    if isinstance(metadata, dict) else None
                )
                if (
                    expected_exposure_us is not None
                    and isinstance(actual_us, (int, float))
                    and abs(actual_us - expected_exposure_us) > tolerance_us
                ):
                    discarded += 1
                    print(
                        "[Camera] Discarded frame: exposure "
                        f"{actual_us / 1_000_000:.3f}s != requested "
                        f"{expected_exposure_us / 1_000_000:.3f}s"
                    )
                    if time.monotonic() > deadline:
                        raise TimeoutError(
                            "Camera did not deliver the requested exposure "
                            f"({expected_exposure_us} us) after "
                            f"{discarded} frames; last={actual_us} us"
                        )
                    continue
                request.save("main", str(filepath))
                raw_path = filepath.with_suffix(".dng")
                request.save_dng(str(raw_path))
                if isinstance(actual_us, (int, float)):
                    print(
                        f"[Camera] Verified exposure {actual_us / 1_000_000:.3f}s "
                        f"(discarded {discarded})"
                    )
                print(f"[Camera] RAW image saved: {raw_path}")
                return metadata
            finally:
                request.release()

    def _require_initialized(self) -> None:

        if not self.initialized or self.camera is None:
            raise RuntimeError(
                "CameraManager is not initialized. "
                "Call initialize() first."
            )

    def _ensure_camera(self) -> None:
        """카메라 객체가 없으면 생성한다."""

        if self.camera is None:
            if self._camera_factory is None:
                try:
                    from picamera2 import Picamera2
                except ImportError as error:
                    raise RuntimeError(
                        "Picamera2 is required on the Raspberry Pi."
                    ) from error

                camera_factory = Picamera2
            else:
                camera_factory = self._camera_factory

            self.camera = camera_factory()
