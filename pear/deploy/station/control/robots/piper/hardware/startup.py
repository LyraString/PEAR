import json
import subprocess
from pathlib import Path
from typing import Any

from pear.deploy.station.control.robots.piper.config import PiperConfig
from pear.deploy.station.control.robots.piper.hardware.cameras import RealSenseCameras
from pear.deploy.station.control.robots.piper.layout import CAN_BITRATE, LAYOUT


class StartupChecks:
    """Find each follower by USB identity and verify the existing SocketCAN settings."""

    SYSFS_NET = Path("/sys/class/net")
    CAN_LINK_TYPE = "280"

    @classmethod
    def can_interfaces(cls) -> dict[str, dict[str, str | None]]:
        interfaces = {}
        for interface in sorted(cls.SYSFS_NET.iterdir()):
            try:
                if (interface / "type").read_text().strip() != cls.CAN_LINK_TYPE:
                    continue
                state = (interface / "operstate").read_text().strip()
                device = (interface / "device").resolve()
                serial = next(
                    (
                        (parent / "serial").read_text().strip()
                        for parent in (device, *device.parents)
                        if (parent / "serial").is_file()
                    ),
                    None,
                )
            except FileNotFoundError:  # a USB-CAN adapter was unplugged during discovery
                continue
            interfaces[interface.name] = {"adapter_serial": serial, "state": state}

        return interfaces

    @classmethod
    def inventory(cls) -> dict[str, Any]:
        return {"can_interfaces": cls.can_interfaces(), "cameras": RealSenseCameras.discover()}

    @classmethod
    def channels(cls, config: PiperConfig) -> dict[str, str]:
        interfaces = cls.can_interfaces()
        channels = {}
        for arm in LAYOUT.arms:
            serial = config.arms[arm].adapter_serial
            if not serial or config.placeholder_key(serial, "adapter_serial"):
                raise ValueError(f"{arm}: configure the follower's USB-CAN adapter_serial")
            matches = [channel for channel, info in interfaces.items() if info["adapter_serial"] == serial]
            if len(matches) != 1:
                raise ValueError(f"{arm}: expected one SocketCAN interface for USB serial {serial}, found {matches}")
            channels[arm] = matches[0]

        return channels

    @staticmethod
    def verify_link(channel: str) -> None:
        info = subprocess.run(
            ["ip", "-details", "-json", "link", "show", "dev", channel],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
        if info.returncode:
            raise ConnectionError(f"{channel}: cannot query SocketCAN link: {info.stderr.strip()}")
        (link,) = json.loads(info.stdout)
        can_data = link.get("linkinfo", {}).get("info_data", {})
        if "UP" not in link.get("flags", []) or can_data.get("state") == "BUS-OFF":
            raise ConnectionError(f"{channel}: SocketCAN link must be up and online")
        bitrate = can_data.get("bittiming", {}).get("bitrate")
        if bitrate != CAN_BITRATE or "FD" in can_data.get("ctrlmode", []):
            raise ValueError(f"{channel}: expected classic CAN at {CAN_BITRATE} bit/s, got {can_data}")
