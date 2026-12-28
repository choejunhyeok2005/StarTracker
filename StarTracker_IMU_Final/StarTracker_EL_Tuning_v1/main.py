"""
main.py

StarTracker Main Program (Compass Integrated)
"""

import asyncio
import socket
import threading
import time

import config
from services.console_logger import start_console_file_logging


# When this file is launched directly, start the tee before importing the
# hardware/application modules so their import-time warnings are saved too.
_early_console_log_session = None
if __name__ == "__main__" and config.CONSOLE_LOG_ENABLED:
    try:
        _early_console_log_session = start_console_file_logging(
            config.CONSOLE_LOG_DIRECTORY
        )
        print(
            "[Main] Console log file: "
            f"{_early_console_log_session.path}"
        )
    except Exception as error:
        print(f"[Main] Console file logging unavailable: {error}")

from communication.ble_manager import BLEManager
from controllers.session_controller import SessionController
from managers.compass_manager import CompassManager
from managers.lcd_manager import install_print_hook, lcd_manager, restore_print_hook
from managers.sensor_manager import SensorManager
from managers.state_manager import SystemState
from managers.tracking_manager import TrackingManager
from services.capture_settings import CaptureSettings
from services.web_server import create_streaming_app



def _stream_display_ip():
    """Discover the active interface address used for outbound routing."""
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 53))
        return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        probe.close()


def _resolve_gnss_startup(sensor, sensor_initialized):
    if sensor_initialized:
        sensor.wait_for_position(timeout=config.GNSS_FIX_TIMEOUT)

    location = sensor.get_location() if sensor.has_fix() else None
    if location is not None:
        sensor.wait_for_utc(timeout=config.GNSS_UTC_TIMEOUT)

    if location is None:
        return (
            (config.GNSS_FALLBACK_LATITUDE, config.GNSS_FALLBACK_LONGITUDE,
             config.GNSS_FALLBACK_ALTITUDE),
            None,
            "[GNSS] No position fix: fallback location + system UTC",
        )
    if sensor.get_utc() is None:
        return location, None, "[GNSS] Position fix available; using system UTC"
    return location, sensor.get_utc, "[GNSS] Position and UTC available from GNSS"


async def _ble_reconnect_monitor(ble, tracking, camera, session):
    """Reconnect BLE independently while autonomous sessions keep running."""
    while True:
        if ble.running:
            await asyncio.sleep(0.5)
            continue
        await asyncio.sleep(config.BLE_RECONNECT_INTERVAL_SECONDS)
        if ble.running:
            continue
        try:
            if not await ble.connect():
                continue
            print("[Main] BLE reconnected.")
            if session.busy:
                continue
            control_fault = any(
                getattr(getattr(tracking.motor, name, None), "fault", None)
                for name in ("imu_feedback", "feedback")
            )
            if control_fault:
                print("[Main] Sensor fault remains latched; motors stay stopped.")
                continue
            with ble._input_lock:
                ble.joy_x = ble.joy_y = 0
                ble.button_pressed = False
                ble.previous_button = False
            camera.start_streaming()
            tracking.motor.resume()
            tracking.state.set_state(SystemState.PREVIEW)
            tracking.manual_enabled = True
        except asyncio.CancelledError:
            raise
        except Exception as error:
            print(f"[Main] BLE reconnect recovery warning: {error}")


async def run_star_tracker() -> None:

    sensor = SensorManager()
    tracking = TrackingManager()
    ble = BLEManager(tracking)
    compass = CompassManager()
    camera = tracking.camera
    session = SessionController(tracking, ble)
    # Loads a saved dashboard exposure before any sequence can start.
    capture_settings = CaptureSettings()
    reconnect_task = None

    install_print_hook()

    try:

        print()
        print("========================================")
        print("             STAR TRACKER")
        print("========================================")
        print()

        # ==================================================
        # 1. GNSS Initialize
        # ==================================================

        print("[Main] GNSS initialization...")

        sensor_initialized = sensor.initialize()

        if not sensor_initialized:
            print("[Main] GNSS initialization failed; applying fallback policy.")

        # ==================================================
        # 2. Hardware + Compass Calibration + IMU Alignment
        # ==================================================

        print("[Main] Hardware initialization & Compass calibration...")

        compass_initialized = compass.initialize()

        if compass_initialized:
            if config.COMPASS_CALIBRATION_ENABLED:
                try:
                    cal_success = await compass.calibrate_async(sample_divisions=25)
                except Exception as error:
                    print(f"[Main] Compass calibration error: {error}")
                    cal_success = False

                if not cal_success:
                    print("Compass cal failed")
                    print("Continuing without cal")
            else:
                compass.disable_motor()
                print("[Main] Compass calibration skipped by configuration")
        else:
            print("Compass init failed")
            print("Continuing without compass")

        alignment_result = tracking.initialize_hardware()

        if alignment_result is not None:
            print(
                "[Main] ALT zero established: "
                f"error={alignment_result.final_error_deg:.3f} deg"
            )

        # ==================================================
        # 3. Wait For GNSS Fix
        # ==================================================

        location, time_provider, gnss_status = _resolve_gnss_startup(
            sensor, sensor_initialized,
        )
        latitude, longitude, altitude = location
        print(gnss_status)

        print()
        print("[Main] GNSS Location")
        print(f"[Main] Latitude  : {latitude:.6f}")
        print(f"[Main] Longitude : {longitude:.6f}")
        print(f"[Main] Altitude  : {altitude:.1f} m")
        print()

        initial_azimuth = compass.get_heading()
        if initial_azimuth is not None:
            print(f"[Main] Initial True North Azimuth: {initial_azimuth:.2f}°")

        # ==================================================
        # 4. GNSS UTC Provider + Observer
        # ==================================================

        tracking.set_time_provider(time_provider)

        tracking.configure_observer(
            latitude=latitude,
            longitude=longitude,
            altitude=altitude,
        )

        # ==================================================
        # 5. BLE Connect
        # ==================================================

        print("[Main] BLE connection...")

        ble_connected = await ble.connect()
        while not ble_connected:
            print(
                "[Main] BLE connection unavailable; retrying in "
                f"{config.BLE_RECONNECT_INTERVAL_SECONDS:.1f}s."
            )
            await asyncio.sleep(config.BLE_RECONNECT_INTERVAL_SECONDS)
            ble_connected = await ble.connect()

        # ==================================================
        # 6. Start Streaming
        # ==================================================

        print("[Main] Starting camera streaming...")

        camera = tracking.camera
        camera.start_streaming()

        print(
            f"[Main] Web stream available at http://"
            f"{_stream_display_ip()}:"
            f"{config.STREAMING_SERVER_PORT}/"
        )
        print(
            f"[Main] Dashboard available at http://"
            f"{_stream_display_ip()}:"
            f"{config.STREAMING_SERVER_PORT}/ui"
        )

        # Flask 서버를 별도 스레드에서 실행
        flask_app = create_streaming_app(camera, tracking=tracking,
                                         settings=capture_settings)

        def run_flask():
            # 0.0.0.0에 바인드 (모든 인터페이스)하되, 출력 메시지에서는 사용자 설정 IP 사용
            flask_app.run(
                host="0.0.0.0",
                port=config.STREAMING_SERVER_PORT,
                debug=False,
                use_reloader=False,
                threaded=True,
            )

        flask_thread = threading.Thread(
            target=run_flask,
            name="FlaskStreamingServer",
            daemon=True,
        )
        flask_thread.start()

        print("[Main] Streaming server started in background")
        reconnect_task = asyncio.create_task(
            _ble_reconnect_monitor(ble, tracking, camera, session),
            name="BLEReconnectMonitor",
        )

        # ==================================================
        # 7. System Ready
        # ==================================================

        print()
        print("========================================")
        print("              SYSTEM READY")
        print("========================================")
        print()
        print("[Control]")
        print("Joystick X : AZ movement")
        print("Joystick Y : ALT movement")
        print("Joystick Click : Start tracking / Stop current session")
        print("Ctrl+C : Program Exit")
        print()

        lcd_manager.write_text(gnss_status + "\n")

        # ==================================================
        # 8. Main Loop
        # ==================================================

        while True:

            await session.run_pending()

            if tracking.capture_completed and config.EXIT_AFTER_CAPTURE:
                print("[Main] Exposure sequence completed; exiting.")
                break

            current_az = compass.get_heading()
            if current_az is not None:
                pass

            await asyncio.sleep(0.5)

        # ==================================================
        # 9. Stop Streaming + Long Exposure
        # ==================================================

        if not tracking.capture_completed:
            tracking.stop_tracking(reason="ble_disconnected")

    except asyncio.CancelledError:
        print("[Main] Program cancellation requested.")
        raise

    except Exception as error:
        print(f"[Main] Unexpected Error: {error}")

    finally:

        print()
        print("[Main] System shutdown started...")

        # Stop motor output before shutting down the input and worker threads.
        try:
            tracking.motor.stop()
        except Exception as error:
            print(f"[Main] Motor Stop Warning: {error}")

        if reconnect_task is not None:
            reconnect_task.cancel()
            try:
                await reconnect_task
            except asyncio.CancelledError:
                pass

        try:
            await ble.disconnect()
        except Exception as error:
            print(f"[Main] BLE Shutdown Warning: {error}")

        try:
            tracking.shutdown()
        except Exception as error:
            print(f"[Main] Tracking Shutdown Warning: {error}")

        try:
            camera.stop_streaming()
        except Exception as error:
            print(f"[Main] Camera Streaming Shutdown Warning: {error}")

        try:
            compass.shutdown()
        except Exception as error:
            print(f"[Main] Compass Shutdown Warning: {error}")

        try:
            sensor.shutdown()
        except Exception as error:
            print(f"[Main] Sensor Shutdown Warning: {error}")

        print("[Main] System shutdown complete.")
        # Prevent further prints from being enqueued to the LCD while we display shutdown text
        try:
            restore_print_hook()
        except Exception:
            pass
        try:
            lcd_manager.clear()
            lcd_manager.write_text("Star Tracker System shutdown...", end="\n")
            time.sleep(5.0)
        except (Exception, KeyboardInterrupt):
            pass
        try:
            lcd_manager.clear()
            lcd_manager.set_backlight(False)
            lcd_manager.close()
        except (Exception, KeyboardInterrupt):
            pass


def main() -> None:

    console_log_session = _early_console_log_session

    if config.CONSOLE_LOG_ENABLED and console_log_session is None:
        try:
            console_log_session = start_console_file_logging(
                config.CONSOLE_LOG_DIRECTORY
            )
            print(
                "[Main] Console log file: "
                f"{console_log_session.path}"
            )
        except Exception as error:
            print(f"[Main] Console file logging unavailable: {error}")

    try:
        asyncio.run(run_star_tracker())
    except KeyboardInterrupt:
        print()
        print("[Main] Program terminated by user.")
        try:
            restore_print_hook()
        except Exception:
            pass
        try:
            lcd_manager.clear()
            lcd_manager.write_text("Star Tracker System shutdown...", end="\n")
            time.sleep(5.0)
        except (Exception, KeyboardInterrupt):
            pass
        try:
            lcd_manager.clear()
            lcd_manager.set_backlight(False)
            lcd_manager.close()
        except (Exception, KeyboardInterrupt):
            pass

    finally:
        if console_log_session is not None:
            console_log_session.close()


if __name__ == "__main__":

    main()
