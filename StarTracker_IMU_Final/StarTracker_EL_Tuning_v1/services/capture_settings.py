"""Capture settings that the web dashboard can change while main.py runs.

Only the pipelined exposure time is adjustable. The pipelined capture loop
reads config.PIPELINED_EXPOSURE_SECONDS once when a sequence starts, so a
change applies from the next sequence. The value is saved to
config.CAPTURE_SETTINGS_PATH and loaded again at the next start. Deleting that
file returns to the config.py value.
"""

import json
import math
import threading
from pathlib import Path

import config


class CaptureSettings:
    def __init__(self, path=None):
        self.path = Path(path or config.CAPTURE_SETTINGS_PATH)
        self.default_exposure_seconds = float(config.PIPELINED_EXPOSURE_SECONDS)
        self.source = "config.py"
        self._lock = threading.Lock()
        self._load()

    @staticmethod
    def limits():
        return (float(config.PIPELINED_EXPOSURE_MIN_SECONDS),
                float(config.PIPELINED_EXPOSURE_MAX_SECONDS))

    @classmethod
    def validate_exposure(cls, value):
        if isinstance(value, bool):
            raise ValueError("노출 시간은 숫자여야 합니다.")
        try:
            seconds = float(value)
        except (TypeError, ValueError):
            raise ValueError("노출 시간은 숫자여야 합니다.") from None
        low, high = cls.limits()
        if not math.isfinite(seconds) or not low <= seconds <= high:
            raise ValueError(f"노출 시간은 {low:g}~{high:g}초 사이여야 합니다.")
        return seconds

    @property
    def exposure_seconds(self):
        return float(config.PIPELINED_EXPOSURE_SECONDS)

    def snapshot(self):
        low, high = self.limits()
        return {"exposure_seconds": self.exposure_seconds,
                "default_exposure_seconds": self.default_exposure_seconds,
                "min_seconds": low, "max_seconds": high,
                "frame_count": int(config.PIPELINED_FRAME_COUNT),
                "source": self.source}

    def set_exposure_seconds(self, value):
        seconds = self.validate_exposure(value)
        with self._lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix(self.path.suffix + ".tmp")
            temporary.write_text(json.dumps({"exposure_seconds": seconds}, indent=2) + "\n",
                                 encoding="utf-8")
            temporary.replace(self.path)
            config.PIPELINED_EXPOSURE_SECONDS = seconds
            self.source = str(self.path)
        print(f"[Settings] Exposure set to {seconds:g} s; applies from the next sequence")
        return seconds

    def reset_exposure(self):
        with self._lock:
            try:
                self.path.unlink()
            except FileNotFoundError:
                pass
            config.PIPELINED_EXPOSURE_SECONDS = self.default_exposure_seconds
            self.source = "config.py"
        print(f"[Settings] Exposure reset to config.py value "
              f"{self.default_exposure_seconds:g} s; applies from the next sequence")
        return self.default_exposure_seconds

    def _load(self):
        if not self.path.exists():
            return
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            seconds = self.validate_exposure(data["exposure_seconds"])
        except Exception as error:
            print(f"[Settings] Ignoring {self.path}: {error}")
            return
        config.PIPELINED_EXPOSURE_SECONDS = seconds
        self.source = str(self.path)
        print(f"[Settings] Exposure {seconds:g} s from {self.path} "
              f"(config.py has {self.default_exposure_seconds:g} s)")
