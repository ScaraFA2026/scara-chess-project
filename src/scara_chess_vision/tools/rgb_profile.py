"""Reversible manual RGB controls for the Jetson's Linux V4L2 camera."""
from contextlib import contextmanager
import re
import subprocess

ALIASES = {
    "auto": ("auto_exposure", "exposure_auto"),
    "exposure": ("exposure_time_absolute", "exposure_absolute"),
    "gain": ("gain",),
    "awb": ("white_balance_automatic", "white_balance_temperature_auto"),
    "kelvin": ("white_balance_temperature",),
    "backlight": ("backlight_compensation",),
}


class RGBControls:
    def __init__(self, device):
        self.device = device
        self.names, self.limits = {}, {}
        listing = self.run("--list-ctrls")
        for key, aliases in ALIASES.items():
            for name in aliases:
                line = re.search(r"^\s*" + name + r"\s+0x\w+.*$", listing, re.M)
                if line:
                    self.names[key] = name
                    self.limits[key] = {k: int(v) for k, v in re.findall(
                        r"(min|max|step)=(-?\d+)", line.group())}
                    break
        if not {"auto", "exposure"} <= self.names.keys():
            raise RuntimeError("RGB device does not advertise manual exposure: " + listing)

    def run(self, *args):
        return subprocess.run(["v4l2-ctl", "-d", self.device, *args], text=True,
                              capture_output=True, timeout=5, check=True).stdout

    def read(self, key):
        name = self.names[key]
        text = self.run("--get-ctrl=" + name)
        return int(re.search(r":\s*(-?\d+)", text).group(1))

    def write(self, key, value):
        self.run("--set-ctrl=" + self.names[key] + "=" + str(value))
        if self.read(key) != value:
            raise RuntimeError(f"RGB {key} did not accept {value}")

    def snapshot(self):
        return {k: self.read(k) for k in self.names}

    def profile(self, milliseconds, initial):
        limits = self.limits["exposure"]
        step = limits.get("step", 1)
        lo, hi = limits["min"], limits["max"]
        target = lo + round((milliseconds * 10 - lo) / step) * step
        if not lo <= target <= hi:
            raise ValueError(f"{milliseconds} ms outside available exposure range {lo/10}..{hi/10} ms")
        profile = {"auto": 1, "exposure": target}
        if "gain" in self.names:
            profile["gain"] = self.limits["gain"]["min"]
        if {"awb", "kelvin"} <= self.names.keys():
            profile.update(awb=0, kelvin=initial["kelvin"])
        if self.limits.get("backlight", {}).get("min") == 0:
            profile["backlight"] = 0
        return profile

    @contextmanager
    def locked(self, profile):
        if (profile.get("auto") != 1 or "exposure" not in profile or
                not set(profile) <= self.names.keys() or
                any(type(v) is not int for v in profile.values()) or
                ("awb" in profile or "kelvin" in profile) and
                (profile.get("awb") != 0 or "kelvin" not in profile)):
            raise ValueError("Invalid manual camera profile for this RGB node")
        order = [k for k in ("auto","awb","exposure","gain","kelvin","backlight") if k in profile]
        previous = {k: self.read(k) for k in order}
        attempted = []
        try:
            for key in order:
                attempted.append(key)
                self.write(key, profile[key])
            yield
        finally:
            errors = []
            for key in reversed(attempted):
                try:
                    self.write(key, previous[key])
                except Exception as error:
                    errors.append(f"{key}: {error}")
            if errors:
                raise RuntimeError("Could not restore RGB controls: " + ", ".join(errors))
