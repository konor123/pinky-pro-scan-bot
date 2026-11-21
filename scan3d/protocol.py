"""스캔 PC ↔ 로봇 TCP 메시지(PLAN 4.4, docs/specs/protocol.md).

메시지는 UTF-8 JSON 한 줄(`\\n`)이고, 머리말의 `color`, `depth`, `ir` 항목 중 `bytes`가 있는 것의
길이만큼 원본 바이트가 이 순서로 뒤따른다. 로봇에서도 쓰므로 표준 라이브러리만 쓴다.
"""
import json
import math
import socket
import threading
import time
import zlib

CTRL_PORT = 7010
STREAM_PORT = 7011
PAYLOAD_KEYS = ("color", "depth", "ir")
MAX_LINE = 16 * 1024 * 1024
SEND_TIMEOUT = 30.0  # 한 메시지를 다 보내는 한도(s). 스냅샷 6 MB도 Wi-Fi에서 넉넉하다.


def _payload_items(obj):
    """머리말에서 바이트가 뒤따르는 항목 (키, dict)를 순서대로."""
    for key in PAYLOAD_KEYS:
        item = obj.get(key)
        if isinstance(item, dict) and "bytes" in item:
            yield key, item


def encode(obj, payloads=()):
    """한 메시지의 전송 바이트."""
    payloads = list(payloads)
    sizes = [item["bytes"] for _, item in _payload_items(obj)]
    if sizes != [len(p) for p in payloads]:
        raise ValueError(f"payload sizes {[len(p) for p in payloads]} != header {sizes}")
    line = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8") + b"\n"
    return b"".join([line, *payloads])


def pack_snapshot(header, streams, compress):
    """머리말에 스트림별 `bytes`를 채우고(압축하면 `zlib`, `raw_bytes`도) (머리말, 바이트 목록)을 돌려준다."""
    hdr = json.loads(json.dumps(header))
    payloads = []
    for key in PAYLOAD_KEYS:
        if key not in streams:
            continue
        data = bytes(streams[key])
        item = hdr.setdefault(key, {})
        item.pop("zlib", None)
        item.pop("raw_bytes", None)
        if compress:
            packed = zlib.compress(data, 1)
            item["zlib"] = True
            item["raw_bytes"] = len(data)
            data = packed
        item["bytes"] = len(data)
        payloads.append(data)
    return hdr, payloads


class Channel:
    """소켓 하나 위의 메시지 주고받기. `send`는 여러 스레드에서 불러도 된다."""

    def __init__(self, sock):
        self.sock = sock
        self._buf = bytearray()
        self._send_lock = threading.Lock()
        self._recv_lock = threading.Lock()

    def send(self, obj, payloads=(), timeout=SEND_TIMEOUT):
        """`recv`가 소켓에 남긴 짧은 한도(예: 0.2 s)와 상관없이 `timeout` 안에 끝까지 보낸다.

        `sendall`은 소켓 한도가 지나면 일부만 보낸 채 멈추므로 쓰지 않는다. 한도를 넘기면 ConnectionError.
        """
        data = memoryview(encode(obj, payloads))
        deadline = time.monotonic() + timeout
        with self._send_lock:
            while data:
                try:
                    n = self.sock.send(data)
                except socket.timeout:
                    if time.monotonic() > deadline:
                        raise ConnectionError(f"send timeout ({timeout} s)") from None
                    continue
                data = data[n:]

    def _fill(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("recv timeout")
        self.sock.settimeout(None if math.isinf(remaining) else remaining)
        try:
            chunk = self.sock.recv(1 << 20)
        except socket.timeout:
            raise TimeoutError("recv timeout") from None
        except OSError as e:
            raise ConnectionError(str(e)) from e
        if not chunk:
            raise ConnectionError("connection closed")
        self._buf += chunk

    def recv(self, timeout=None):
        """다음 메시지 (obj, payloads). 끊기면 ConnectionError, 시간이 지나면 TimeoutError.

        시간이 지나도 받은 바이트는 버리지 않으므로 다음 recv가 이어서 읽는다.
        """
        deadline = math.inf if timeout is None else time.monotonic() + timeout
        with self._recv_lock:
            while True:
                end = self._buf.find(b"\n")
                if end >= 0:
                    break
                if len(self._buf) > MAX_LINE:
                    raise ConnectionError("line too long")
                self._fill(deadline)
            obj = json.loads(self._buf[:end].decode("utf-8"))
            items = list(_payload_items(obj)) if isinstance(obj, dict) else []
            total = end + 1 + sum(int(item["bytes"]) for _, item in items)
            while len(self._buf) < total:
                self._fill(deadline)
            payloads = []
            pos = end + 1
            for _, item in items:
                n = int(item["bytes"])
                data = bytes(self._buf[pos:pos + n])
                pos += n
                if item.pop("zlib", False):
                    data = zlib.decompress(data)
                    raw = item.pop("raw_bytes", len(data))
                    if raw != len(data):
                        raise ValueError(f"zlib size {len(data)} != raw_bytes {raw}")
                    item["bytes"] = len(data)
                payloads.append(data)
            del self._buf[:total]
            return obj, payloads

    def close(self):
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()


def connect(host, port, timeout=5.0):
    """연결 시간 한도만 정한다. 요청별 한도는 recv(timeout)로 준다."""
    sock = socket.create_connection((host, port), timeout=timeout)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return Channel(sock)


def encode_scan(t, angle_min, angle_inc, range_min, range_max, ranges_m):
    """LaserScan 값 → `scan` 메시지. 무효값(유한하지 않음, 범위 밖)은 0 mm."""
    mm = []
    for r in ranges_m:
        r = float(r)
        if math.isfinite(r) and range_min <= r <= range_max:
            mm.append(int(round(r * 1000.0)))
        else:
            mm.append(0)
    return {"type": "scan", "t": float(t), "angle_min": float(angle_min), "angle_inc": float(angle_inc),
            "range_min": float(range_min), "range_max": float(range_max), "ranges_mm": mm}


def decode_scan(msg):
    """`scan` 메시지 → `ranges`(m, 무효값 inf)."""
    return {"t": msg["t"], "angle_min": msg["angle_min"], "angle_inc": msg["angle_inc"],
            "range_min": msg["range_min"], "range_max": msg["range_max"],
            "ranges": [v / 1000.0 if v > 0 else math.inf for v in msg["ranges_mm"]]}
