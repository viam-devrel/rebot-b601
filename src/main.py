import asyncio

from grpclib.server import Server as _GrpcServer
from viam.module.module import Module

# Importing the models registers them (EasyResource).
from .rebot_b601.arm import B601Arm  # noqa: F401
from .rebot_b601.discovery import B601Discovery  # noqa: F401
from .rebot_b601.gripper import B601Gripper  # noqa: F401

# Workaround: on Python >= 3.12, asyncio's Server.wait_closed() also waits for every client
# connection to close. viam-server sends SIGTERM before it drops its connection to the
# module, so the module sat out the 10 s stop timeout and was SIGKILLed on every
# reconfigure, restart and shutdown. Once the server has closed, close the clients too.
# ponytail: uses grpclib/asyncio private attributes (_server, _server_closed_fut, _clients);
# remove once viam-sdk ships viamrobotics/viam-python-sdk#1326.
_wait_closed = _GrpcServer.wait_closed


async def _wait_closed_dropping_clients(self: _GrpcServer) -> None:
    if self._server is not None and self._server_closed_fut is not None:
        await self._server_closed_fut
        if hasattr(self._server, "close_clients"):  # Python 3.13+
            self._server.close_clients()
        else:  # 3.12 keeps the connections in _clients; 3.10/3.11 never waited on them
            for transport in list(getattr(self._server, "_clients", ())):
                transport.close()
    await _wait_closed(self)


_GrpcServer.wait_closed = _wait_closed_dropping_clients  # type: ignore[method-assign]

if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
