"""Discovery service: propose ready-to-paste configs for every attached B601.

A B601-DM is identified by its USB vendor/product id from sysfs, so discovery never
opens its serial port and cannot disturb a device another driver is using. The emitted
configs carry the stable /dev/serial/by-id path, so a machine with several USB serial
devices never depends on enumeration order.

A B601-RS sits behind a generic CAN adapter, so the only way to find one is to ask:
each CAN channel this module is not already driving is opened, RobStride ids 1-7 are
pinged (no enable, no setpoint, no write) and the channel is closed again. Joints 1-6
answering is a B601-RS.
"""

import asyncio
import sys
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from viam.proto.app.robot import ComponentConfig, Frame
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.services.discovery import Discovery
from viam.utils import ValueTypes, dict_to_struct

from . import bus

ARM_MODEL = "devrel:rebot-b601:arm"
GRIPPER_MODEL = "devrel:rebot-b601:gripper"


RS_ARM_IDS = set(range(1, 7))


def _find_rs_channels() -> List[str]:
    found = []
    for channel in bus.can_channels():
        if bus.SharedBus.vendor_of(channel) is not None:
            continue  # this module already drives it: probing would only disturb a live arm
        ids = bus.probe_robstride(channel)
        if ids is None:
            if sys.platform == "darwin":
                break  # PCAN channels are numbered in order: the first one missing ends the list
            continue
        if RS_ARM_IDS.issubset(ids):
            found.append(channel)
    return found


class B601Discovery(Discovery, EasyResource):
    MODEL = "devrel:rebot-b601:discovery"

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        pass

    async def discover_resources(
        self, *, extra: Optional[Mapping[str, ValueTypes]] = None, timeout: Optional[float] = None
    ) -> List[ComponentConfig]:
        arms: List[Dict[str, Any]] = [{"port": board.path} for board in bus.find_b601_ports()]
        arms += [{"variant": "rs", "port": ch} for ch in await asyncio.to_thread(_find_rs_channels)]
        configs: List[ComponentConfig] = []
        for i, attrs in enumerate(arms):
            suffix = "" if i == 0 else f"-{i + 1}"
            arm_name = f"rebot-arm{suffix}"
            arm = ComponentConfig(
                name=arm_name,
                api="rdk:component:arm",
                model=ARM_MODEL,
                attributes=dict_to_struct(attrs),
                frame=Frame(parent="world"),
            )
            gripper = ComponentConfig(
                name=f"rebot-gripper{suffix}",
                api="rdk:component:gripper",
                model=GRIPPER_MODEL,
                attributes=dict_to_struct({"arm": arm_name}),  # takes the arm's variant and port
                depends_on=[arm_name],
                frame=Frame(parent=arm_name),
            )
            configs += [arm, gripper]
        return configs

    async def do_command(
        self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, Any]:
        """``{"serial_ports": true}`` lists every USB serial device with its USB identity."""
        if command.get("serial_ports"):
            return {
                "serial_ports": [
                    {
                        "device": p.device,
                        "by_id": p.by_id or "",
                        "vid": p.vid,
                        "pid": p.pid,
                        "serial": p.serial,
                        "product": p.product,
                        "b601": (p.vid, p.pid) == ("2e88", "4603"),
                    }
                    for p in bus.usb_serial_ports()
                ]
            }
        raise ValueError(f"unknown command(s): {sorted(command)}; supported: serial_ports")
