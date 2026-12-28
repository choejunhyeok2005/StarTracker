"""Capture settings that the web dashboard can change while main.py runs.

Adjustable: the pipelined exposure time and frame count. The pipelined capture
loop reads config.PIPELINED_EXPOSURE_SECONDS and config.PIPELINED_FRAME_COUNT
once when a sequence starts, so a change applies from the next sequence. Changed
values are saved to config.CAPTURE_SETTINGS_PATH and loaded again at the next
start; a value that was never changed keeps following config.py. Deleting that
file returns both to the config.py values.
"""

import json
import math
import threading
from pathlib import Path

import config

FIELDS = {
    "exposure_seconds": "PIPELINED_EXPOSURE_SECONDS",
    "frame_count": "PIPELINED_FRAME_COUNT",
}


class CaptureSettings:
    def __init__(self, path=None):
        self.path = Path(path or config.CAPTURE_SETTINGS_PATH)
        self.defaults = {
            "exposure_seconds": float(config.PIPELINED_EXPOSURE_SECONDS),
            "frame_count": int(config.PIPELINED_FRAME_COUNT),
        }
        self._saved = {}
        self._lock = threading.Lock()
        self._load()

    # ---------------------------------------------- validation

    @staticmethod
    def exposure_limits():
        return (float(config.PIPELINED_EXPOSURE_MIN_SECONDS),
                float(config.PIPELINED_EXPOSURE_MAX_SECONDS))

    @staticmethod
    def frame_count_limits():
        return (int(config.PIPELINED_FRAME_COUNT_MIN),
                int(config.PIPELINED_FRAME_COUNT_MAX))

    @classmethod
    def validate_exposure(cls, value):
        if isinstance(value, bool):
            raise ValueError("노출 시간은 숫자여야 합니다.")
        try:
            seconds = float(value)
        except (TypeError, ValueError):
            raise ValueError("노출 시간은 숫자여야 합니다.") from None
        low, high = cls.exposure_limits()
        if not math.isfinite(seconds) or not low <= seconds <= high:
            raise ValueError(f"노출 시간은 {low:g}~{high:g}초 사이여야 합니다.")
        return seconds

    @classmethod
    def validate_frame_count(cls, value):
        message = "촬영 장수는 정수여야 합니다."
        if isinstance(value, bool):
            raise ValueError(message)
        if isinstance(value, str):
            value = value.strip()
            if not value.lstrip("+").isdecimal():
                raise ValueError(message)
            value = int(value)
        elif isinstance(value, float):
            if not value.is_integer():
                raise ValueError(message)
            value = int(value)
        elif not isinstance(value, int):
            raise ValueError(message)
        low, high = cls.frame_count_limits()
        if not low <= value <= high:
            raise ValueError(f"촬영 장수는 {low}~{high}장 사이여야 합니다.")
        return value

    VALIDATORS = {"exposure_seconds": "validate_exposure",
                  "frame_count": "validate_frame_count"}

    # ---------------------------------------------- values

    @property
    def exposure_seconds(self):
        return float(config.PIPELINED_EXPOSURE_SECONDS)

    @property
    def frame_count(self):
        return int(config.PIPELINED_FRAME_COUNT)

    @property
    def source(self):
        return str(self.path) if self._saved else "config.py"

    def snapshot(self):
        exposure_low, exposure_high = self.exposure_limits()
        frame_low, frame_high = self.frame_count_limits()
        return {"exposure_seconds": self.exposure_seconds,
                "default_exposure_seconds": self.defaults["exposure_seconds"],
                "min_seconds": exposure_low, "max_seconds": exposure_high,
                "frame_count": self.frame_count,
                "default_frame_count": self.defaults["frame_count"],
                "min_frame_count": frame_low, "max_frame_count": frame_high,
                "total_exposure_seconds": self.exposure_seconds * self.frame_count,
                "saved": sorted(self._saved),
                "source": self.source}

    def update(self, changes):
        """Validate every value first, then save and apply them together."""
        if not isinstance(changes, dict) or not changes:
            raise ValueError("바꿀 값이 없습니다.")
        unknown = sorted(set(changes) - set(FIELDS))
        if unknown:
            raise ValueError(f"바꿀 수 없는 항목입니다: {', '.join(unknown)}")
        values = {name: getattr(self, self.VALIDATORS[name])(value)
                  for name, value in changes.items()}
        with self._lock:
            saved = dict(self._saved, **values)
            self._write(saved)
            self._saved = saved
            for name, value in values.items():
                setattr(config, FIELDS[name], value)
        print("[Settings] " + ", ".join(f"{name}={value:g}" for name, value in values.items())
              + "; applies from the next sequence")
        return self.snapshot()

    def set_exposure_seconds(self, value):
        return self.update({"exposure_seconds": value})["exposure_seconds"]

    def set_frame_count(self, value):
        return self.update({"frame_count": value})["frame_count"]

    def reset(self):
        with self._lock:
            try:
                self.path.unlink()
            except FileNotFoundError:
                pass
            self._saved = {}
            for name, attribute in FIELDS.items():
                setattr(config, attribute, self.defaults[name])
        print(f"[Settings] Reset to config.py values "
              f"({self.defaults['frame_count']} x {self.defaults['exposure_seconds']:g} s); "
              "applies from the next sequence")
        return self.snapshot()

    # ---------------------------------------------- file

    def _write(self, saved):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix(self.path.suffix + ".tmp")
        temporary.write_text(json.dumps(saved, indent=2, sort_keys=True) + "\n",
                             encoding="utf-8")
        temporary.replace(self.path)

    def _load(self):
        if not self.path.exists():
            return
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("not a JSON object")
        except Exception as error:
            print(f"[Settings] Ignoring {self.path}: {error}")
            return
        for name, attribute in FIELDS.items():
            if name not in data:
                continue
            try:
                value = getattr(self, self.VALIDATORS[name])(data[name])
            except ValueError as error:
                print(f"[Settings] Ignoring {name} in {self.path}: {error}")
                continue
            self._saved[name] = value
            setattr(config, attribute, value)
            print(f"[Settings] {name}={value:g} from {self.path} "
                  f"(config.py has {self.defaults[name]:g})")
