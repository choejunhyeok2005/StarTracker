"""
config.py

StarTracker 전체 설정

현재 기준 하드웨어:
- Raspberry Pi 5
- 17HM19-2004S, 0.9°/full step
- TMC2209, 1/32 microstep
- AZ : STEP BCM 22 / DIR BCM 27
- ALT: STEP BCM 10 / DIR BCM 9
- Raspberry Pi HQ Camera + 16 mm Lens
- GY-NEO6MV2 GNSS
- Astrometry.net Offline Plate Solving
"""


# =========================================================
# Motor Mechanical Specification
# =========================================================

# 17HM19-2004S
MOTOR_FULL_STEP_ANGLE = 0.9

# 360° / 0.9° = 400 full steps
MOTOR_FULL_STEPS_PER_REVOLUTION = 400

# TMC2209 마이크로스텝 설정
MICROSTEP = 32

# 최종 기계 감속비
GEAR_RATIO = 27

# 모터 마이크로스텝 1회당 최종 출력축 이동 각도
#
# 0.9 / 32 / 24
# = 약 0.01125°
STEP_ANGLE = (
    MOTOR_FULL_STEP_ANGLE
    / MICROSTEP
    / GEAR_RATIO
)

# 최종 출력축을 1° 움직이는 데 필요한 스텝 수
#
# 약 960 steps/degree
STEPS_PER_DEGREE = 1.0 / STEP_ANGLE

# 축별 실측 배율: 1펄스에 실제 출력축이 움직이는 각도 / STEP_ANGLE.
# calibrate_steps.py가 출력하는 ratio 값을 그대로 넣는다. 1.0 = 계산값 그대로.
# 예: AZ가 계산보다 2배 움직이면 AZ_STEP_RATIO = 2.0
ALT_STEP_RATIO = 1.0
AZ_STEP_RATIO = 1.0


# =========================================================
# Motor GPIO
#
# 실제 BLE 조이스틱 2축 테스트에서 동작 확인된 핀
# BCM 번호 기준
# =========================================================

# AZ 축
MOTOR_BASE_STEP_PIN = 10 #22
MOTOR_BASE_DIR_PIN = 9 #27

# EL 축을 프로젝트에서는 ALT 축으로 사용
MOTOR_MOUNT_STEP_PIN = 22#10
MOTOR_MOUNT_DIR_PIN = 27 #9

# 논리적으로 각도가 증가할 때 드라이버 DIR 핀에 출력할 값.
# ALT 값은 IMU probe가 성공하면 런타임에 자동 갱신된다.
MOTOR_AZ_POSITIVE_DIRECTION = True
MOTOR_ALT_POSITIVE_DIRECTION = True


# =========================================================
# Optional Motor Driver GPIO
# =========================================================

# 현재 실제 작동 테스트에서는 STEP/DIR만 사용했으므로
# 연결이 확인되기 전까지 None으로 유지한다.
MOTOR_ENABLE_PIN = None
MOTOR_MS1_PIN = 1
MOTOR_MS2_PIN = 0

MOTOR_ENABLE_ACTIVE_LOW = True

# 마이크로스텝 핀 조합은 현재 소프트웨어에서 변경하지 않는다.
# TMC2209 하드웨어 설정을 그대로 사용한다.
DEFAULT_MOTOR_MODE = None
MICROSTEP_MODE_TABLE = {}


# =========================================================
# Motor Pulse
# =========================================================

# Tracking에서 사용하는 STEP 신호의 HIGH/LOW 각각의 시간
#
# 실제 수동 테스트에서는
# 0.003 / 0.0015 / 0.0007초가 동작했다.
# Tracking 기본값은 비교적 안정적인 0.001초로 사용한다.
MOTOR_PULSE_DELAY = 0.001


# =========================================================
# Motor Position Control
# =========================================================

# Tracking Loop 한 번에 축별로 이동할 최대 스텝 수
MAX_STEP_PER_UPDATE = 5

# Optional encoder feedback. Hardware model/pins are not selected yet.
# counts_per_rev: x4 decoded counts per FINAL OUTPUT AXIS revolution.
# Motor-shaft encoder: include gearing, but downstream backlash is unobserved.
ENCODER_ENABLED = False
ENCODER_AXES = {
    "ALT": {"pins": (None, None), "counts_per_rev": None, "sign": 1},
    "AZ": {"pins": (None, None), "counts_per_rev": None, "sign": 1},
}
ENCODER_MAX_SAMPLE_AGE = 0.2
ENCODER_MAX_CONTROL_GAP = 0.5
ENCODER_STALL_TIMEOUT = 3.0
ENCODER_STALL_MIN_MOVEMENT = 0.005
ENCODER_STALL_COMMAND_DEG = 0.05
CONTROL_TELEMETRY_ENABLED = True
# Conservative starting gains, NOT hardware-tuned. Units: degrees, seconds.
POSITION_PID = {
    "ALT": dict(kp=2.0, ki=0.0, kd=0.0, max_speed=0.10,
                max_acceleration=0.20, tolerance=0.01),
    "AZ": dict(kp=2.0, ki=0.0, kd=0.0, max_speed=0.10,
               max_acceleration=0.20, tolerance=0.01),
}

# 목표에 도달했다고 판단할 각도 오차
ANGLE_TOLERANCE = 0.03

# ALT 출력축 안전 범위
MIN_ALTITUDE = 0.0
MAX_ALTITUDE = 90.0

# 수동 조작은 IMU 정렬 위치(ALT 0°) 아래로도 움직일 수 있다.
# 실제 리미트 스위치가 없으므로 필요할 때만 별도 소프트 제한을 켠다.
MANUAL_ALT_SOFT_LIMITS_ENABLED = False
MANUAL_MIN_ALTITUDE = -30.0
MANUAL_MAX_ALTITUDE = 90.0


# =========================================================
# Dual MPU6050 Initial ALT Alignment
# =========================================================

IMU_ENABLED = True
IMU_REQUIRED = True

# Continuous EL feedback using the existing upper MPU6050. AZ stays step-based.
# Disable this flag to restore startup-alignment-only operation.
IMU_TRACKING_ENABLED = True
IMU_FILTER_MODE = "kalman"  # "kalman" (default) or legacy "lowpass"
IMU_KALMAN_Q_ANGLE = 0.01  # angle process noise spectral density, deg^2/s
IMU_KALMAN_Q_BIAS = 0.0001  # bias random walk, (deg/s)^2/s
IMU_KALMAN_R_ANGLE = 0.09  # gravity angle measurement variance, deg^2
IMU_KALMAN_INITIAL_BIAS_VARIANCE = 0.01  # (deg/s)^2 after startup calibration
IMU_GYRO_X_SIGN = 1  # gyro X must increase with atan2(accel Y, accel Z)
IMU_GYRO_MAX_RATE_DPS = 100.0  # saturation/large unexpected motion rejection
IMU_GYRO_CALIBRATION_SAMPLES = 100
IMU_GYRO_CALIBRATION_INTERVAL = 0.01
IMU_GYRO_CALIBRATION_MAX_READ_SECONDS = 1.25  # startup only; tracking keeps 150 ms
IMU_GYRO_CALIBRATION_SETTLE = 0.25
IMU_GYRO_CALIBRATION_MAX_STD_DPS = 0.30
IMU_GYRO_CALIBRATION_MAX_TILT_RANGE = 0.80  # prior stationary trial override
IMU_GYRO_CALIBRATION_MAX_BIAS_DPS = 5.0
# MATLAB trial gains selected for fewer IMU deadline resets and lower error.
# EL stops at stop_tolerance and resumes above tolerance (degrees).
# 2026-12-28: 0.150/0.135 -> 0.10/0.06 (18/11 px at 20.17"/px). On 2026-11-20
# the filtered IMU EL noise had a std of about 0.02 deg. stop_tolerance is
# 3x that, so noise cannot keep the PID running; the restart band sits 2x
# above it. The slower IMU wander (about 0.05 deg per 5 s) is not
# controllable here, so going much lower mostly chases IMU error.
# Not yet verified on hardware.
IMU_TRACKING_PID = dict(kp=0.315, ki=0.005, kd=0.125, max_speed=0.05,
                        max_acceleration=0.20, tolerance=0.10,
                        stop_tolerance=0.06)
# Sidereal feedforward: step both axes by the target's own Alt/Az change each
# update, so feedback only trims residual error (matlab/compare_tracking_strategies.m).
TRACKING_FEEDFORWARD_ENABLED = True
# A larger target change between two updates is a new target or slew, not
# sidereal motion; it is left to feedback instead of being fed forward.
TRACKING_FEEDFORWARD_MAX_STEP_DEG = 0.05
# During each long exposure drive feedforward only: no IMU EL PID and no AZ
# tolerance correction, so IMU noise cannot move the image. Safety reads,
# limits, stall and deadline handling still run.
TRACKING_HOLD_FEEDBACK_DURING_EXPOSURE = True
IMU_TRACKING_FILTER_TAU = 0.25  # seconds; first-order low-pass on gravity tilt
IMU_TRACKING_MAX_READ_SECONDS = 0.15
# Tracking-only recovery: withhold both axes until fresh readings agree.
IMU_DEADLINE_RECOVERY_ATTEMPTS = 3
IMU_DEADLINE_RECOVERY_GOOD_SAMPLES = 2
IMU_DEADLINE_RECOVERY_MAX_SECONDS = 5.0
IMU_TRACKING_MAX_GAP = 0.5
IMU_TRACKING_MAX_JUMP_DEG = 5.0
IMU_TRACKING_LIMIT_MARGIN_DEG = 1.0  # reject gross limit violation despite noise
IMU_TRACKING_MIN_GRAVITY_G = 0.75
IMU_TRACKING_MAX_GRAVITY_G = 1.25
IMU_TRACKING_GRAVITY_RETRIES = 3
IMU_TRACKING_GRAVITY_RETRY_INTERVAL = 0.005
IMU_TRACKING_STALL_SECONDS = 8.0
IMU_TRACKING_STALL_COMMAND_DEG = 0.30
IMU_TRACKING_STALL_MOVEMENT_DEG = 0.05

IMU_I2C_BUS = 1
IMU_BASE_ADDRESS = 0x68
IMU_UPPER_ADDRESS = 0x69

# 두 센서를 물리적으로 평행하게 둔 상태에서 측정한 장착 편차.
# corrected pitch = measured pitch - offset
IMU_BASE_PITCH_OFFSET_DEG = 0.0
IMU_UPPER_PITCH_OFFSET_DEG = 0.0

IMU_FILTER_SAMPLES = 11
IMU_SAMPLE_INTERVAL_SECONDS = 0.01

IMU_LEVEL_TOLERANCE_DEG = 0.2
IMU_STABLE_READS_REQUIRED = 3

# direction=True 시험 이동 후 실제 pitch 변화 방향을 자동 판별한다.
IMU_DIRECTION_PROBE_STEPS = 240
IMU_MIN_PROBE_RESPONSE_DEG = 0.08

IMU_PROPORTIONAL_GAIN = 0.65
IMU_MIN_CORRECTION_STEPS = 8
IMU_MAX_CORRECTION_STEPS = 960
IMU_MOTOR_PULSE_DELAY = MOTOR_PULSE_DELAY
IMU_SETTLE_SECONDS = 0.25

IMU_ALIGNMENT_TIMEOUT_SECONDS = 60.0
IMU_MAX_ALIGNMENT_ITERATIONS = 80
IMU_MAX_RELATIVE_TRAVEL_DEG = 30.0 
IMU_MAX_WORSENING_COUNT = 3
IMU_WORSENING_MARGIN_DEG = 0.1


# =========================================================
# Tracking
# =========================================================

# Tracking Loop 주기
# 0.05초 = 20 Hz
TRACKING_INTERVAL = 0.05

# Plate Solving 보정 간격
CORRECTION_INTERVAL = 120.0

# 성공한 보정 횟수가 이 값에 도달하면 자동 촬영 단계로 이동
MAX_CORRECTION_COUNT = 15

# 연속 Plate Solving 실패가 이 값에 도달하면 세션을 중단한다.
MAX_CONSECUTIVE_CORRECTION_FAILURES = 3


# =========================================================
# Tracking Log
# =========================================================

# 세션마다 Tracking Log와 Plate Solving 결과 JSON을 저장한다.
TRACKING_LOG_DIRECTORY = "data/logs"

# 프로그램의 stdout/stderr 전체를 터미널과 파일에 동시에 저장한다.
CONSOLE_LOG_ENABLED = True
CONSOLE_LOG_DIRECTORY = "data/logs"


# =========================================================
# Camera
# =========================================================

CAMERA_IMAGE_WIDTH = 4056
CAMERA_IMAGE_HEIGHT = 3040
CAMERA_FORMAT = "RGB888"

# 카메라 시작 후 안정화 시간
CAMERA_WARMUP_SECONDS = 2.0

# 노출과 Gain 설정 후 적용 대기 시간
CAMERA_CONTROL_SETTLE_SECONDS = 0.5

# 요청한 노출과 실제 프레임 노출(metadata ExposureTime)의 허용 오차 비율.
# 벗어난 프레임(이전 설정으로 찍힌 프레임)은 버리고 다시 받는다.
CAMERA_EXPOSURE_RELATIVE_TOLERANCE = 0.01
# 맞는 프레임을 기다리는 최대 시간 = 3 x 노출 + 이 여유값(초)
CAMERA_CAPTURE_TIMEOUT_MARGIN_SECONDS = 30.0


# =========================================================
# Plate Solving Image Capture
# =========================================================

PLATE_IMAGE_PATH = "data/images/plate_current.jpg"

PLATE_EXPOSURE_SECONDS = 5.0
PLATE_ANALOGUE_GAIN = 4.0


# =========================================================
# Streaming (BLE + Web Camera Feed)
# =========================================================

# Flask 웹 서버 설정
BLE_RECONNECT_INTERVAL_SECONDS = 3.0
STREAMING_SERVER_HOST = "0.0.0.0"
STREAMING_SERVER_PORT = 8000

# 스트리밍 카메라 해상도 (preview용, 낮을수록 빠름)
STREAMING_RESOLUTION = (1280, 720)
STREAMING_JPEG_QUALITY = 80


# =========================================================
# Final Image Capture
# =========================================================

FINAL_IMAGE_PATH = "data/images/final_result.jpg"

# 현재 알고리즘상의 최종 장노출 시간
LONG_EXPOSURE_SECONDS = 180.0
LONG_EXPOSURE_ANALOGUE_GAIN = 2.0

# ALT/AZ 마운트의 시야 회전을 줄이기 위한 기본 촬영 방식.
FINAL_CAPTURE_MODE = "sequence"
FINAL_SEQUENCE_DIRECTORY = "data/images/final_sequence"
FINAL_SUBEXPOSURE_SECONDS = 10.0
FINAL_FRAME_COUNT = 3

# Start long exposures immediately after the initial target solve.
PIPELINED_CAPTURE_ENABLED = True
PIPELINED_EXPOSURE_SECONDS = 10.0
PIPELINED_FRAME_COUNT = 6
# The web dashboard (/ui) can change PIPELINED_EXPOSURE_SECONDS and
# PIPELINED_FRAME_COUNT within these limits. A changed value is saved to
# CAPTURE_SETTINGS_PATH, overrides the value above at the next start, and
# applies from the next sequence. During an exposure only feedforward moves the
# axes, so drift grows with the exposure time while the step ratio is unmeasured
# (ALT/AZ_STEP_RATIO = 1.0).
PIPELINED_EXPOSURE_MIN_SECONDS = 1.0
PIPELINED_EXPOSURE_MAX_SECONDS = 120.0
PIPELINED_FRAME_COUNT_MIN = 1
PIPELINED_FRAME_COUNT_MAX = 100
CAPTURE_SETTINGS_PATH = "data/capture_settings.json"
# True: the last exposure has no solve/correction running alongside it.
PIPELINED_SKIP_FINAL_CORRECTION = True
# Solve the previous frame and wait for pointing to settle before the next exposure.
PIPELINED_WAIT_FOR_SETTLE = True
PIPELINED_SETTLE_TIMEOUT_SECONDS = 30.0
PIPELINED_SETTLE_SAMPLES = 5
EXIT_AFTER_CAPTURE = True

# 각 장노출 프레임이 저장된 뒤 다음 프레임을 시작하기 전 대기시간.
# 0이면 불필요한 공백 없이 바로 다음 프레임을 촬영한다.
FINAL_FRAME_INTERVAL_SECONDS = 0.0

# 장노출 시퀀스 중 이 프레임 수마다 plate solving drift 보정을 실행한다.
# 0이면 장노출 중 추가 drift correction을 하지 않는다.
FINAL_DRIFT_CORRECTION_EVERY_FRAMES = 3


# =========================================================
# Astrometry.net Plate Solving
#
# 기존 Raspberry Pi HQ Camera + 16 mm 렌즈 환경에서
# index 4115로 성공했던 설정을 유지한다.
# =========================================================

PLATE_SCALE_UNITS = "degwidth"

# Raspberry Pi HQ Camera의 전체 센서와 16 mm 렌즈 조합은
# 가로 시야각이 약 22도이므로 그 주변을 우선 검색한다.
# 실제 장착 상태에서 측정한 시야각이 다르면 이 범위를 조정한다.
PLATE_SCALE_LOW = 15.0
PLATE_SCALE_HIGH = 30.0

PLATE_DOWNSAMPLE = 4

# solve-field 최대 실행 대기 시간
PLATE_SOLVE_TIMEOUT = 120.0


# =========================================================
# GNSS
# =========================================================

GNSS_PORT = "/dev/serial0"
GNSS_BAUDRATE = 9600
GNSS_READ_TIMEOUT = 1.0

# 유효한 위치 Fix 최대 대기 시간
GNSS_FIX_TIMEOUT = 300.0

# 위치 Fix 취득 후 GNSS UTC를 추가로 기다리는 시간
GNSS_UTC_TIMEOUT = 5.0

# GNSS 성공으로 인정할 최소 위성 수
GNSS_MIN_SATELLITES = 1

# GNSS Fix를 얻지 못했을 때 사용할 관측 위치
GNSS_FALLBACK_LATITUDE = 37.5
GNSS_FALLBACK_LONGITUDE = 127.0
GNSS_FALLBACK_ALTITUDE = 0.0


# ==================================================
# Compass & Stepper Motor Configuration
# ==================================================
COMPASS_I2C_BUS = 1
COMPASS_I2C_ADDR = 0x0D
MAGNETIC_DECLINATION = 8.0  # 한국 자기편각 (도)

COMPASS_STEP_PIN = 10  # STEP 신호 핀
COMPASS_DIR_PIN = 9  # DIR 신호 핀
COMPASS_EN_PIN = 25  # ENABLE 핀
COMPASS_CALIBRATION_ENABLED =False

MOTOR_STEPS_PER_REV = 400
MICROSTEP = 32
GEAR_RATIO = 27.0
