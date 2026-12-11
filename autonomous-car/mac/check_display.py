"""Check the same HTTP page and WebSocket-to-VNC connection used by the browser."""
import argparse
import base64
import hashlib
import http.client
import os
import socket
import struct


def read_exact(stream, count):
    data = stream.read(count)
    if len(data) != count:
        raise ValueError("Incomplete VNC response")
    return data


def check(port, raw=False):
    if raw:
        with socket.create_connection(("127.0.0.1", port), timeout=2) as sock, sock.makefile("rb") as stream:
            if not read_exact(stream, 12).startswith(b"RFB "):
                raise ValueError("Missing VNC greeting")
        return
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=2)
    try:
        conn.request("GET", "/vnc.html")
        page = conn.getresponse()
        if page.status != 200 or b"novnc" not in page.read(131072).lower():
            raise ValueError("Missing noVNC page")
    finally:
        conn.close()
    key = base64.b64encode(os.urandom(16)).decode()
    accept = base64.b64encode(hashlib.sha1((key+"258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest())
    with socket.create_connection(("127.0.0.1", port), timeout=2) as sock, sock.makefile("rb") as stream:
        sock.sendall((f"GET /websockify HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n"
                      f"Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
                      "Sec-WebSocket-Version: 13\r\nSec-WebSocket-Protocol: binary\r\n\r\n").encode())
        if stream.readline(4096).split()[1:2] != [b"101"]:
            raise ValueError("WebSocket upgrade failed")
        accepted = False
        for _ in range(64):
            line = stream.readline(4096).strip()
            if not line:
                break
            name, _, value = line.partition(b":")
            if name.lower()==b"sec-websocket-accept" and value.strip()==accept:
                accepted = True
        if not accepted:
            raise ValueError("Invalid WebSocket handshake")
        greeting = bytearray()
        while len(greeting)<12:
            opcode, length = read_exact(stream, 2)
            if opcode & 15 not in (0, 2) or length & 128:
                raise ValueError("Expected a binary VNC greeting")
            if length == 126:
                length = struct.unpack("!H",read_exact(stream, 2))[0]
            if not 0 < length <= 1024:
                raise ValueError("Invalid VNC greeting length")
            greeting.extend(read_exact(stream, length))
        if not greeting.startswith(b"RFB "):
            raise ValueError("Missing VNC greeting through WebSocket")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", type=int)
    parser.add_argument("--rfb", action="store_true")
    args = parser.parse_args()
    try:
        check(args.port, args.rfb)
    except (OSError, ValueError, http.client.HTTPException) as error:
        parser.exit(1, f"{error}\n")
