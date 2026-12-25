"""Run with two wired SPLDSL Mini-ADSL DMT boards connected over USB Serial.

Requires pyserial. Close any open serial terminals on the boards before running.
Verifies v2 DMT telemetry (0xA6) over SLIP USB CDC, retrain -> Showtime,
bidirectional ARQ text & Opus voice, Pico-to-Pico wire speedtest, and
(with --stream) Opus-sized packet delivery.
"""
import argparse
from collections import Counter
import glob
import secrets
import struct
import subprocess
import threading
import time

import serial

SLIP_END = 0xC0
SLIP_ESC = 0xDB
SLIP_ESC_END = 0xDC
SLIP_ESC_ESC = 0xDD

CHAN_RX = 0x01
CHAN_STATS = 0x02
CHAN_TX = 0x03
CHAN_LOG = 0x04
STATS_MAGIC_V2 = 0xA6


def slip_encode(channel: int, payload: bytes) -> bytes:
    out = bytearray([SLIP_END])
    for b in bytes([channel]) + payload:
        if b == SLIP_END:
            out.extend([SLIP_ESC, SLIP_ESC_END])
        elif b == SLIP_ESC:
            out.extend([SLIP_ESC, SLIP_ESC_ESC])
        else:
            out.append(b)
    out.append(SLIP_END)
    return bytes(out)


def parse_stats(data: bytes):
    if len(data) < 214 or data[0] != STATS_MAGIC_V2:
        return None
    link_state, active_tones, max_mod_bits = data[1], data[2], data[3]
    tx_bps, rx_bps = struct.unpack_from("<II", data, 4)
    snr_db, vpp_mv, dc_mv = struct.unpack_from("<fff", data, 12)
    fec_corr, crc_err, tx_frames, rx_frames, rtt_ms = struct.unpack_from("<IIIIH", data, 36)
    bits_per_tone = list(data[54 + 64 + 32 : 54 + 64 + 64])
    diagnostics = struct.unpack_from("<ffII", data, 214) if len(data) >= 230 else None
    return {
        "diagnostics": diagnostics,
        "link": link_state,
        "tones": active_tones,
        "max_bits": max_mod_bits,
        "tx_bps": tx_bps,
        "rx_bps": rx_bps,
        "snr_db": snr_db,
        "vpp_mv": vpp_mv,
        "dc_mv": dc_mv,
        "fec": fec_corr,
        "crc": crc_err,
        "tx": tx_frames,
        "rx": rx_frames,
        "rtt_ms": rtt_ms,
        "bits_per_tone": bits_per_tone,
    }


def find_pico_ports():
    ports = {}
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        out = subprocess.check_output(["udevadm", "info", "-q", "property", "-n", dev], text=True)
        for line in out.splitlines():
            if line == "ID_MODEL_ID=000a":
                ports["A"] = dev
            elif line == "ID_MODEL_ID=0009":
                ports["B"] = dev
    if "A" not in ports or "B" not in ports:
        raise RuntimeError(f"Expected both Pico W (000a) and Pico 2 W (0009), found {ports}")
    return ports["A"], ports["B"]


class SlipNode:
    def __init__(self, path: str, idx: int, on_frame):
        self.ser = serial.Serial(path, 115200, timeout=0.05)
        self.idx = idx
        self.on_frame = on_frame
        self._stop = False
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def send(self, payload: bytes):
        self.ser.write(slip_encode(CHAN_TX, payload))
        self.ser.flush()

    def _reader(self):
        buf = bytearray()
        in_esc = False
        while not self._stop:
            chunk = self.ser.read(512)
            for b in chunk:
                if b == SLIP_END:
                    if len(buf) >= 2:
                        self.on_frame(self.idx, buf[0], bytes(buf[1:]))
                    buf.clear()
                    in_esc = False
                elif in_esc:
                    in_esc = False
                    buf.append(SLIP_END if b == SLIP_ESC_END else SLIP_ESC if b == SLIP_ESC_ESC else b)
                elif b == SLIP_ESC:
                    in_esc = True
                elif len(buf) < 300:
                    buf.append(b)

    def close(self):
        self._stop = True
        self._thread.join(timeout=0.5)
        self.ser.close()


def wait_until(predicate, timeout, description):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError(description)
        time.sleep(0.02)


def main(stream: bool, bitrate: int):
    dev_a, dev_b = find_pico_ports()
    print(f"Found Pico A (Master): {dev_a}, Pico B (Slave): {dev_b}", flush=True)

    lock = threading.Lock()
    latest = {}
    packets = Counter()
    speedtest_reports_a = []
    last_log = {}

    def on_frame(node: int, chan: int, data: bytes):
        with lock:
            if chan == CHAN_STATS:
                parsed = parse_stats(data)
                if parsed:
                    latest[node] = parsed
            elif chan == CHAN_RX:
                if node == 0 and len(data) >= 12 and data[0] == 6:
                    state = data[1]
                    elapsed_ms, bytes_acked, bps = struct.unpack_from("<HII", data, 2)
                    speedtest_reports_a.append(
                        {"state": state, "elapsed_ms": elapsed_ms, "bytes": bytes_acked, "bps": bps}
                    )
                    return
                packets[node, data] += 1
            elif chan == CHAN_LOG:
                last_log[node] = data.decode(errors="replace")

    node_a = SlipNode(dev_a, 0, on_frame)
    node_b = SlipNode(dev_b, 1, on_frame)
    nodes = [node_a, node_b]

    try:
        wait_until(lambda: len(latest) == 2, 6, "Missing v2 DMT telemetry over USB Serial")

        # Retrain and verify Showtime.
        start = time.monotonic()
        node_a.send(bytes([4, 1, 0]))
        time.sleep(0.25)
        with lock:
            latest.clear()
        wait_until(
            lambda: all(latest.get(i, {}).get("link") == 3 for i in range(2)),
            10,
            "Mini-ADSL DMT failed to reach Showtime after retrain",
        )
        locked = time.monotonic()

        for i, label in enumerate(("A", "B")):
            st = latest[i]
            print(
                f"Node {label}: Showtime tones={st['tones']} max_bits={st['max_bits']} "
                f"raw={st['rx_bps']} bps SNR={st['snr_db']:.1f} dB Vpp={st['vpp_mv']:.0f} mV "
                f"RTT={st['rtt_ms']} ms CRC_err={st['crc']} (locked in {locked - start:.2f}s)",
                flush=True,
            )

            if st["diagnostics"]:
                loss, noise, tx, demod = st["diagnostics"]
                print(f"  path loss={loss:.2f} dB preamble noise={noise:.1f} mVrms TX={tx} us demod={demod} us")

        # Bidirectional 64-byte UTF-8 ARQ text + Opus voice roundtrip.
        seq = secrets.randbelow(512)
        with lock:
            packets.clear()
        expected = Counter()
        for i, node in enumerate(nodes):
            seq = (seq + 1) % 512
            tag = seq.to_bytes(2, "little")
            prefix = bytes([65 + i])
            payload = prefix + ("測試🌍".encode() * 6 + b"DMT")
            text = b"\x01" + tag + payload
            node.send(text)
            expected[1 - i, text] += 1
            expected[i, b"\x02" + tag] += 1

            opus_body = bytes([0xAA] * 45)
            voice_tx = b"\x03\x01" + prefix + opus_body
            voice_rx = b"\x03\x01" + prefix + bytes([len(opus_body)]) + opus_body
            node.send(voice_tx)
            expected[1 - i, voice_rx] += 1

        wait_until(lambda: not (expected - packets), 8, "Missing bidirectional text, ACK, or Opus voice")
        time.sleep(0.3)
        if packets != expected:
            raise AssertionError(f"Unexpected packets: {packets - expected}")
        print(f"Bidirectional ARQ text + Opus voice passed ({sum(packets.values())} packets)", flush=True)

        # Pico-to-Pico wire speedtest (5 s).
        with lock:
            speedtest_reports_a.clear()
            before_speed = latest.copy()
        node_a.send(bytes([6, 1]))
        time.sleep(5.0)
        node_a.send(bytes([6, 0]))
        time.sleep(0.4)
        if not speedtest_reports_a:
            raise AssertionError("No Pico-to-Pico speedtest reports received")
        last = speedtest_reports_a[-1]
        print(
            f"Pico-to-Pico wire speedtest: {last['bps']} bit/s "
            f"({last['bytes']} B in {last['elapsed_ms']/1000:.2f}s, state={last['state']})",
            flush=True,
        )
        with lock:
            after_speed = latest.copy()
        for i, label in enumerate(("A", "B")):
            before, after = before_speed[i], after_speed[i]
            print(
                f"Node {label} RX during speed test: "
                f"valid={after['rx'] - before['rx']} errors={after['crc'] - before['crc']} "
                f"FEC corrections={after['fec'] - before['fec']} "
                f"final bits/tone={dict(Counter(after['bits_per_tone']))}",
                flush=True,
            )
        if last["bps"] < 8000:
            raise AssertionError(f"Wire speedtest too low: {last['bps']} bit/s")

        if stream:
            # Synthetic constant-rate packets matching Opus frames (20 ms for 48k, 60 ms for 6/12/24k).
            with lock:
                packets.clear()
            frame_ms = 20 if bitrate == 48 else 60
            frame_bytes = bitrate * frame_ms // 8
            total_frames = round(4800 / frame_ms)
            t0 = time.monotonic()
            for s in range(total_frames):
                node_a.send(bytes([3, 1, s]) + bytes([s]) * frame_bytes)
                time.sleep(max(0, t0 + (s + 1) * (frame_ms / 1000.0) - time.monotonic()))
            time.sleep(1.5)
            received = []
            with lock:
                snap_pkts = dict(packets)
            for (n, pkt), count in snap_pkts.items():
                if n != 1 or pkt[:2] != bytes([3, 1]):
                    raise AssertionError("Unexpected packet during Opus stream test")
                pos = 3
                while pos < len(pkt):
                    flen = pkt[pos]
                    pos += 1
                    if flen != frame_bytes or pos + flen > len(pkt):
                        raise AssertionError(f"Damaged Opus frame len={flen}")
                    s = pkt[pos]
                    if pkt[pos : pos + flen] != bytes([s]) * frame_bytes or s >= total_frames:
                        raise AssertionError("Damaged Opus payload")
                    received.extend([s] * count)
                    pos += flen
            if len(received) != len(set(received)):
                raise AssertionError("Duplicate Opus frames")
            print(
                f"DMT Opus {bitrate}k stream delivered {len(received)}/{total_frames} frames ({1000.0 / frame_ms:.1f} fps)",
                flush=True,
            )
            if len(received) < total_frames - 2:
                raise AssertionError(f"Sustained Opus loss: {len(received)}/{total_frames}")

        for i in range(2):
            if i in last_log:
                print(f"Log {i}: {last_log[i]}", flush=True)
    finally:
        node_a.close()
        node_b.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stream", action="store_true", help="Test sustained Opus packet transport")
    parser.add_argument("--bitrate", type=int, choices=[6, 12, 24, 48], default=12, help="Stream rate in kbps")
    args = parser.parse_args()
    main(args.stream, args.bitrate)
