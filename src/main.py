import asyncio
import weakref

from grpclib.server import Server as _GrpcServer
from viam.module.module import Module

# Importing the models registers them (EasyResource).
from .rebot_b601.arm import B601Arm  # noqa: F401
from .rebot_b601.discovery import B601Discovery  # noqa: F401
from .rebot_b601.gripper import B601Gripper  # noqa: F401

# Workaround: on Python >= 3.12, asyncio's Server.wait_closed() also waits for every client
# connection to close. viam-server sends SIGTERM before it drops its connection to the
# module, so the module sat out the 10 s stop timeout and was SIGKILLed on every
# reconfigure, restart and shutdown. Track each connection and close it with the server.
# Same approach as viamrobotics/viam-python-sdk#1326; remove once viam-sdk ships it.
# ponytail: patches grpclib's private _protocol_factory; pinned by viam-sdk<0.86.
_protocol_factory = _GrpcServer._protocol_factory
_close = _GrpcServer.close


def _tracked_protocol_factory(self: _GrpcServer):
    protocol = _protocol_factory(self)
    self.__dict__.setdefault("_open_protocols", weakref.WeakSet()).add(protocol)
    return protocol


def _close_with_clients(self: _GrpcServer) -> None:
    _close(self)
    for protocol in list(self.__dict__.get("_open_protocols", ())):
        if getattr(protocol, "connection", None) is not None:
            protocol.connection.close()


_GrpcServer._protocol_factory = _tracked_protocol_factory  # type: ignore[method-assign]
_GrpcServer.close = _close_with_clients  # type: ignore[method-assign]

if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
