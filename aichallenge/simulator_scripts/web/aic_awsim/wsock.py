"""A minimal standard-library WebSocket server (text frames only) for images without the websockets package."""
import asyncio
import base64
import hashlib
import struct
from urllib.parse import urlsplit

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MAX_MESSAGE = 1024 * 1024


class ConnectionClosed(Exception):
    pass


class WebSocket:
    def __init__(self, reader, writer, path, headers):
        self.reader, self.writer = reader, writer
        self.path, self.headers = path, headers
        self.closed = False
        self.lock = asyncio.Lock()

    async def _write(self, opcode, payload):
        size = len(payload)
        if size < 126:
            head = struct.pack(">BB", 0x80 | opcode, size)
        elif size < 65536:
            head = struct.pack(">BBH", 0x80 | opcode, 126, size)
        else:
            head = struct.pack(">BBQ", 0x80 | opcode, 127, size)
        async with self.lock:
            self.writer.write(head + payload)
            await self.writer.drain()

    async def send(self, text):
        if self.closed:
            raise ConnectionClosed()
        try:
            await self._write(0x1, text.encode("utf-8"))
        except OSError as error:
            self.closed = True
            raise ConnectionClosed() from error

    async def close(self, code=1000, reason=""):
        if not self.closed:
            self.closed = True
            try:
                await self._write(0x8, struct.pack(">H", code) + reason.encode("utf-8"))
            except OSError:
                pass
        self.writer.close()

    async def _frame(self):
        first, second = await self.reader.readexactly(2)
        size = second & 0x7F
        if size == 126:
            size = struct.unpack(">H", await self.reader.readexactly(2))[0]
        elif size == 127:
            size = struct.unpack(">Q", await self.reader.readexactly(8))[0]
        if size > MAX_MESSAGE or not second & 0x80:  # clients must mask
            raise ConnectionClosed()
        mask = await self.reader.readexactly(4)
        data = await self.reader.readexactly(size)
        key = (mask * (size // 4 + 1))[:size]  # one big-int XOR instead of a per-byte Python loop
        data = (int.from_bytes(data, "little") ^ int.from_bytes(key, "little")).to_bytes(size, "little")
        return first & 0x80, first & 0x0F, data

    def __aiter__(self):
        return self

    async def __anext__(self):
        parts = []
        try:
            while True:
                final, opcode, data = await self._frame()
                if opcode == 0x8:
                    await self.close()
                    raise StopAsyncIteration
                if opcode == 0x9:
                    await self._write(0xA, data)
                    continue
                if opcode in (0x0, 0x1, 0x2):
                    parts.append(data)
                    if sum(map(len, parts)) > MAX_MESSAGE:
                        raise ConnectionClosed()
                    if final:
                        return b"".join(parts).decode("utf-8")
        except (asyncio.IncompleteReadError, ConnectionClosed, OSError, UnicodeDecodeError):
            self.closed = True
            self.writer.close()
            raise StopAsyncIteration


def _response(writer, status, body=b"", content_type="text/plain", extra=()):
    head = ["HTTP/1.1 %s" % status, "Content-Type: %s" % content_type, "Content-Length: %d" % len(body),
            "Cache-Control: no-cache", "Connection: close", *extra]
    writer.write(("\r\n".join(head) + "\r\n\r\n").encode("latin-1") + body)


async def serve(on_websocket, on_http, host, port):
    """on_websocket(ws, key_accept) must accept() or reject(); on_http(method, path, headers) returns
    (status, body, content_type, extra_headers) or None for 404."""

    async def handle(reader, writer):
        try:
            request = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 10)
            lines = request.decode("latin-1").split("\r\n")
            method, target = lines[0].split(" ")[:2]
            headers = {}
            for line in lines[1:]:
                if ":" in line:
                    key, value = line.split(":", 1)
                    headers[key.strip().lower()] = value.strip()
            path = urlsplit(target).path
            if headers.get("upgrade", "").lower() == "websocket" and "sec-websocket-key" in headers:
                accept = base64.b64encode(hashlib.sha1((headers["sec-websocket-key"] + GUID).encode()).digest())
                await on_websocket(WebSocket(reader, writer, path, headers), accept.decode())
                return
            result = on_http(method, path, headers) if method in ("GET", "OPTIONS") else None
            if result is None:
                _response(writer, "404 Not Found", b"not found\n")
            else:
                _response(writer, *result)
            await writer.drain()
            writer.close()
        except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, asyncio.TimeoutError, ValueError, OSError):
            writer.close()

    return await asyncio.start_server(handle, host, port)


def accept(ws, key_accept):
    ws.writer.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                     "Sec-WebSocket-Accept: %s\r\n\r\n" % key_accept).encode("latin-1"))


def reject(ws, status="403 Forbidden"):
    _response(ws.writer, status, b"forbidden\n")
    ws.writer.close()
