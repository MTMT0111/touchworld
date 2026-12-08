from __future__ import annotations

import asyncio
import base64
import hashlib
import json
import struct
from typing import Awaitable, Callable

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def build_ws_accept_key(sec_ws_key: str) -> str:
    digest = hashlib.sha1((sec_ws_key.strip() + _WS_GUID).encode("ascii")).digest()
    return base64.b64encode(digest).decode("ascii")


def encode_ws_text_frame(text: str) -> bytes:
    payload = text.encode("utf-8")
    n = len(payload)
    if n < 126:
        header = struct.pack("!BB", 0x81, n)
    elif n < 65536:
        header = struct.pack("!BBH", 0x81, 126, n)
    else:
        header = struct.pack("!BBQ", 0x81, 127, n)
    return header + payload


async def read_ws_frame(reader: asyncio.StreamReader) -> tuple[int, bytes] | None:
    try:
        hdr = await reader.readexactly(2)
    except (asyncio.IncompleteReadError, ConnectionResetError, OSError):
        return None
    b1, b2 = hdr[0], hdr[1]
    opcode = b1 & 0x0F
    masked = (b2 & 0x80) != 0
    length = b2 & 0x7F
    if length == 126:
        ext = await reader.readexactly(2)
        length = struct.unpack("!H", ext)[0]
    elif length == 127:
        ext = await reader.readexactly(8)
        length = struct.unpack("!Q", ext)[0]

    mask_key = await reader.readexactly(4) if masked else b""
    payload = bytearray(await reader.readexactly(length)) if length else bytearray()
    if masked:
        for i in range(length):
            payload[i] ^= mask_key[i % 4]
    return opcode, bytes(payload)


class StandaloneTwinServer:
    """
    零第三方依赖的 asyncio HTTP/1.1 + RFC6455 WebSocket 孪生网关服务器。
    在未安装 FastAPI/Uvicorn 的环境中也能完整提供 TwinUI 页面、REST API 与双向 WS 推送。
    """

    def __init__(
        self,
        http_handler: Callable[[str, str, bytes], tuple[int, str, bytes]],
        ws_clients: set[asyncio.StreamWriter],
        ws_message_handler: Callable[[dict], Awaitable[None]],
    ):
        self.http_handler = http_handler
        self.ws_clients = ws_clients
        self.ws_message_handler = ws_message_handler

    async def handle_client(
        self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter
    ) -> None:
        try:
            raw_head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=5.0)
        except Exception:
            writer.close()
            return

        lines = raw_head.decode("utf-8", errors="replace").split("\r\n")
        if not lines or " " not in lines[0]:
            writer.close()
            return

        parts = lines[0].split(" ")
        method = parts[0].upper()
        target = parts[1] if len(parts) > 1 else "/"
        path = target.split("?", 1)[0]

        headers: dict[str, str] = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        if headers.get("upgrade", "").lower() == "websocket" and path == "/ws/twin":
            ws_key = headers.get("sec-websocket-key", "")
            if not ws_key:
                writer.close()
                return
            accept = build_ws_accept_key(ws_key)
            resp = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
            ).encode("ascii")
            writer.write(resp)
            await writer.drain()
            self.ws_clients.add(writer)
            try:
                while True:
                    frame = await read_ws_frame(reader)
                    if frame is None:
                        break
                    opcode, payload = frame
                    if opcode == 0x8:  # Close
                        break
                    if opcode == 0x9:  # Ping
                        writer.write(b"\x8A" + bytes([len(payload)]) + payload)
                        await writer.drain()
                        continue
                    if opcode == 0x1:  # Text
                        try:
                            msg = json.loads(payload.decode("utf-8"))
                            if isinstance(msg, dict):
                                await self.ws_message_handler(msg)
                        except Exception:
                            pass
            finally:
                self.ws_clients.discard(writer)
                try:
                    writer.close()
                except Exception:
                    pass
            return

        content_len = int(headers.get("content-length", "0") or "0")
        body = b""
        if content_len > 0:
            body = await reader.readexactly(min(content_len, 1_048_576))

        status, content_type, resp_body = self.http_handler(method, path, body)
        reason = {200: "OK", 400: "Bad Request", 404: "Not Found", 500: "Internal Server Error"}.get(
            status, "OK"
        )
        hdr = (
            f"HTTP/1.1 {status} {reason}\r\n"
            f"Content-Type: {content_type}\r\n"
            f"Content-Length: {len(resp_body)}\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Connection: close\r\n\r\n"
        ).encode("ascii")
        writer.write(hdr + resp_body)
        await writer.drain()
        writer.close()
