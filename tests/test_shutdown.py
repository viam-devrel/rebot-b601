"""SIGTERM with a client still connected: the module must exit, not wait for viam-server's SIGKILL."""

import asyncio
import tempfile

from grpclib.client import Channel
from viam.proto.module import ModuleServiceStub, ReadyRequest
from viam.rpc.server import Server

import src.main  # noqa: F401  (installs the shutdown workaround)


async def test_serve_returns_on_close_while_a_client_is_still_connected():
    # pytest's tmp_path overflows macOS's 104-byte unix socket path limit.
    sock = tempfile.mkdtemp(prefix="b601") + "/m.sock"
    server = Server(resources=[])
    serving = asyncio.create_task(server.serve(path=sock, log_level=None))
    for _ in range(100):
        if server._server._server is not None or serving.done():
            break
        await asyncio.sleep(0.01)
    assert not serving.done(), serving.exception()

    # Like viam-server: one connection, opened by a call and kept open through SIGTERM.
    channel = Channel(path=sock)
    try:
        try:
            await ModuleServiceStub(channel).Ready(ReadyRequest(parent_address=""))
        except Exception:
            pass  # no module service registered; only the open connection matters
        server._server.close()  # what grpclib's graceful_exit does on SIGTERM
        await asyncio.wait_for(serving, 2.0)
    finally:
        channel.close()
        serving.cancel()
