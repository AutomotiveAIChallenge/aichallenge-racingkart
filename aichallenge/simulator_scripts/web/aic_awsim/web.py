"""Serve an AWSIM WebGL build and relay its Agent API WebSockets to the usual local TCP ports."""
import asyncio
import ipaddress
import json
import mimetypes
import struct
from pathlib import Path
from urllib.parse import unquote, urlsplit

from . import wsock

MAX_ENDPOINT = 4
OPEN, CLOSE = "!open", "!close"
ENCODINGS = {".gz": "gzip", ".br": "br"}
LOOPBACK = ("localhost", "127.0.0.1", "[::1]")


def _frame(text):
    body = text.encode("utf-8")
    return struct.pack(">I", len(body)) + body


def _error(code):
    return _frame('{"type":"error","protocol":3,"code":"%s"}' % code)


class _Endpoint:
    """One browser WebSocket; its TCP port is open only while the WebSocket is."""

    def __init__(self, ws):
        self.ws = ws
        self.writer = None
        self.idle = asyncio.Event()
        self.idle.set()

    async def on_tcp(self, reader, writer):
        try:
            # The browser confirms every close, so a new session never receives the previous one's data.
            await asyncio.wait_for(self.idle.wait(), 2)
        except asyncio.TimeoutError:
            pass
        if not self.idle.is_set():
            writer.write(_error("too_many_sessions"))
            writer.close()
            return
        self.idle.clear()
        self.writer = writer
        try:
            await self.ws.send(OPEN)
            while True:
                size = struct.unpack(">I", await reader.readexactly(4))[0]
                if not 0 < size <= wsock.MAX_MESSAGE:
                    raise ValueError("bad_frame")
                await self.ws.send((await reader.readexactly(size)).decode("utf-8"))
        except ValueError:  # includes UnicodeDecodeError
            writer.write(_error("bad_frame"))
        except (asyncio.IncompleteReadError, OSError):
            pass
        except wsock.ConnectionClosed:
            print("[web] session ended: the browser went away", flush=True)
        finally:
            writer.close()
            if self.writer is writer:
                self.writer = None
                try:
                    await self.ws.send(CLOSE)
                except wsock.ConnectionClosed:
                    pass

    async def pump_browser(self):
        async for text in self.ws:
            if text == CLOSE:
                writer, self.writer = self.writer, None
                if writer is not None:
                    writer.close()
                self.idle.set()
                continue
            writer = self.writer
            if writer is None:
                continue
            writer.write(_frame(text))
            try:
                await asyncio.wait_for(writer.drain(), 5)
            except (asyncio.TimeoutError, OSError):
                writer.transport.abort()


def _not_rebindable(netloc):
    """DNS rebinding needs a domain name, so a same-origin page must be on an IP literal or localhost."""
    hostname = netloc.rsplit(":", 1)[0] if not netloc.endswith("]") else netloc
    if hostname in LOOPBACK:
        return True
    try:
        ipaddress.ip_address(hostname.strip("[]"))
        return True
    except ValueError:
        return False


class WebRelay:
    """build_dir=None relays only; args are served at /args for a page hosted elsewhere."""

    def __init__(self, build_dir=None, base_port=50051, args=None, allow_origins=()):
        self.root = Path(build_dir).resolve() if build_dir else None
        self.base_port = base_port
        self.args = args
        # Pages hosted elsewhere (e.g. https://dev.aichallenge-board.jsae.or.jp) that may drive this relay.
        self.allow_origins = {origin.rstrip("/") for origin in allow_origins if origin}
        self.active = set()
        self.listening = set()

    def _origin_allowed(self, headers):
        origin = headers.get("origin")
        if origin is None:
            return True
        if origin in self.allow_origins:
            return True
        netloc = urlsplit(origin).netloc
        return (netloc == headers.get("host") and _not_rebindable(netloc)) or netloc.rsplit(":", 1)[0] in LOOPBACK

    def _http(self, method, path, headers):
        cors = ("Access-Control-Allow-Origin: %s" % headers["origin"],) if self._origin_allowed(headers) and "origin" in headers else ()
        if method == "OPTIONS":
            # Chrome's preflight before an https page reads this loopback relay.
            if path != "/args" or not cors:
                return None
            return "204 No Content", b"", "text/plain", cors + ("Access-Control-Allow-Private-Network: true", "Vary: Origin")
        if path == "/args" and self.args is not None:
            return "200 OK", json.dumps(self.args).encode(), "application/json", cors
        if self.root is None or method != "GET":
            return None
        file = (self.root / unquote(path).lstrip("/")).resolve()
        if file.is_dir():
            file = file / "index.html"
        if self.root not in file.parents or not file.is_file():
            return None
        encoding = ENCODINGS.get(file.suffix)
        name = file.stem if encoding else file.name
        mime = "application/wasm" if name.endswith(".wasm") else mimetypes.guess_type(name)[0]
        extra = ("Content-Encoding: %s" % encoding,) if encoding else ()
        return "200 OK", file.read_bytes(), mime or "application/octet-stream", extra

    async def _agent(self, ws, key_accept):
        tail = ws.path[len("/agent/"):] if ws.path.startswith("/agent/") else ""
        index = int(tail) if tail.isdigit() else -1
        if not self._origin_allowed(ws.headers):
            wsock.reject(ws)
            return
        if not 0 <= index <= MAX_ENDPOINT or index in self.active:
            wsock.reject(ws, "409 Conflict")
            return
        wsock.accept(ws, key_accept)
        self.active.add(index)
        endpoint = _Endpoint(ws)
        port = self.base_port + index
        server = None
        try:
            server = await asyncio.start_server(endpoint.on_tcp, "127.0.0.1", port)
            self.listening.add(index)
            print("[web] browser connected: Agent API on 127.0.0.1:%d" % port, flush=True)
            await endpoint.pump_browser()
        except OSError as error:
            print("[web] cannot listen on 127.0.0.1:%d: %s" % (port, error), flush=True)
            await ws.close(1013, "port unavailable")
        finally:
            if server is not None:
                server.close()
            if endpoint.writer is not None:
                endpoint.writer.close()
            self.listening.discard(index)
            self.active.discard(index)
            await ws.close()

    def serve(self, host="127.0.0.1", http_port=8080):
        return wsock.serve(self._agent, self._http, host, http_port)

    async def serve_forever(self, host="127.0.0.1", http_port=8080):
        server = await self.serve(host, http_port)
        async with server:
            await server.serve_forever()


def run(build_dir, host="127.0.0.1", http_port=8080, base_port=50051):
    if not (Path(build_dir) / "index.html").is_file():
        raise SystemExit("WebGL build not found: %s/index.html" % build_dir)

    print("[web] http://%s:%d/?agent-api=on&agent-api-port=%d&vehicles=1" % (host, http_port, base_port), flush=True)
    try:
        asyncio.run(WebRelay(build_dir, base_port).serve_forever(host, http_port))
    except KeyboardInterrupt:
        pass
