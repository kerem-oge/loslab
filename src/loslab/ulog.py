"""Minimal dependency-free PX4 ULog reader.

Decodes only the data messages of the requested topics. Format:
https://docs.px4.io/main/en/dev_log/ulog_file_format.html
pyulog can be used as well if installed; this module exists so the project
runs without extra dependencies.
"""
from __future__ import annotations

import struct
from pathlib import Path

import numpy as np

_BASIC = {
    "int8_t": ("b", 1), "uint8_t": ("B", 1), "int16_t": ("h", 2), "uint16_t": ("H", 2),
    "int32_t": ("i", 4), "uint32_t": ("I", 4), "int64_t": ("q", 8), "uint64_t": ("Q", 8),
    "float": ("f", 4), "double": ("d", 8), "bool": ("?", 1), "char": ("c", 1),
}


def _parse_field(f: str):
    ftype, name = f.strip().split(" ")
    count = 1
    if "[" in ftype:
        ftype, n = ftype[:-1].split("[")
        count = int(n)
    return ftype, count, name


def read_topics(path: str | Path, topics: dict[str, list[str]], multi_id: int = 0):
    """topics: {"vehicle_angular_velocity": ["timestamp", "xyz"]}
    Returns: {topic: {field: np.ndarray}}; array fields have shape (N, k).
    """
    data = Path(path).read_bytes()
    if data[:7] != b"ULog\x01\x12\x35":
        raise ValueError("not a ULog file")
    pos = 16
    formats: dict[str, list] = {}
    msg_ids: dict[int, str] = {}
    rows: dict[str, list[bytes]] = {t: [] for t in topics}
    n = len(data)

    while pos + 3 <= n:
        size, mtype = struct.unpack_from("<HB", data, pos)
        body = data[pos + 3: pos + 3 + size]
        pos += 3 + size
        if mtype == ord("F"):
            name, fields = body.decode("ascii", "ignore").split(":", 1)
            formats[name] = [_parse_field(x) for x in fields.split(";") if x.strip()]
        elif mtype == ord("A"):
            mid, = struct.unpack_from("<B", body, 0)
            msg_id, = struct.unpack_from("<H", body, 1)
            name = body[3:].decode("ascii", "ignore")
            if name in topics and mid == multi_id:
                msg_ids[msg_id] = name
        elif mtype == ord("D"):
            msg_id, = struct.unpack_from("<H", body, 0)
            t = msg_ids.get(msg_id)
            if t is not None:
                rows[t].append(body[2:])

    def size_of(fmt_name):
        total = 0
        for ftype, count, _ in formats[fmt_name]:
            total += (_BASIC[ftype][1] if ftype in _BASIC else size_of(ftype)) * count
        return total

    out = {}
    for topic, wanted in topics.items():
        layout, off = {}, 0
        for ftype, count, name in formats[topic]:
            sz = _BASIC[ftype][1] if ftype in _BASIC else size_of(ftype)
            layout[name] = (ftype, count, off)
            off += sz * count
        recs = rows[topic]
        # records may be written without trailing padding bytes: pad with zeros
        buf = np.frombuffer(b"".join(r[:off].ljust(off, b"\0") for r in recs), dtype=np.uint8)
        buf = buf.reshape(-1, off)
        res = {}
        for name in wanted:
            ftype, count, o = layout[name]
            code, sz = _BASIC[ftype]
            dt = np.dtype("<" + code)
            arr = buf[:, o:o + sz * count].copy().view(dt).reshape(-1, count)
            res[name] = arr[:, 0] if count == 1 else arr
        out[topic] = res
    return out


def body_rates(path: str | Path):
    """Body angular rate [rad/s] (N, 3) and time [s].

    Uses sensor_combined.gyro_rad first (unfiltered, ~200 Hz by default; contains vibration),
    otherwise vehicle_angular_velocity (filtered, usually at a lower rate)."""
    for topic, field in (("sensor_combined", "gyro_rad"), ("vehicle_angular_velocity", "xyz")):
        try:
            d = read_topics(path, {topic: ["timestamp", field]})[topic]
        except KeyError:
            continue
        if len(d["timestamp"]):
            t = (d["timestamp"].astype(np.int64) - int(d["timestamp"][0])) * 1e-6
            return t, d[field].astype(float), topic
    raise ValueError("no angular-rate topic found")


def airborne_window(path: str | Path) -> tuple[float, float] | None:
    """First takeoff to the next landing [s] from vehicle_land_detected (in sensor_combined time)."""
    d = read_topics(path, {"vehicle_land_detected": ["timestamp", "landed"],
                           "sensor_combined": ["timestamp"]})
    sc = d["sensor_combined"]["timestamp"].astype(np.int64)
    t0, t_last = sc[0], (sc[-1] - sc[0]) * 1e-6
    ts = (d["vehicle_land_detected"]["timestamp"].astype(np.int64) - t0) * 1e-6
    landed = d["vehicle_land_detected"]["landed"].astype(bool)
    ok = (ts >= 0) & (ts <= t_last)          # drop corrupt / zero-timestamp records
    ts, landed = ts[ok], landed[ok]
    up = np.where(~landed)[0]
    if not len(up):
        return None
    start = ts[up[0]]
    after = np.where(landed & (ts > start))[0]
    end = ts[after[0]] if len(after) else ts[-1]
    return float(start), float(end)


class BaseMotion:
    """Fast (t -> θ, ω) function from a measured body angular rate.

    θ is the integral of ω, high-pass filtered at 0.05 Hz to remove long-term gyro
    drift. Values are precomputed on a grid with step h = dt/2; a call is just an
    index lookup.
    """

    def __init__(self, t_src, w_src, t_start, duration, dt):
        from scipy.signal import butter, sosfiltfilt
        self.h = dt / 2
        tg = np.arange(0, duration + 2 * dt, self.h)
        w = np.interp(t_start + tg, t_src, w_src)
        w = w - w.mean()
        th = np.cumsum(w) * self.h
        sos = butter(2, 0.05, "highpass", fs=1 / self.h, output="sos")
        self.th = sosfiltfilt(sos, th)
        self.w = w
        self.n = len(tg)

    def __call__(self, t):
        k = min(int(round(t / self.h)), self.n - 1)
        return self.th[k], self.w[k]
