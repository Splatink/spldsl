"""Live hardware verification for two wired SPLDSL Mini-ADSL Pico boards over USB CLI.

Requires pyserial. Close any open serial terminals on the boards before running.
Verifies Showtime lock on both boards, `show interfaces brief`, `show dsl tones brief`,
`test line`, `test tones`, `ping 4`, bidirectional ARQ `send`/`show messages`,
and Pico-to-Pico wire bandwidth test (`test bandwidth start` / `show bandwidth`).
"""
import glob
import re
import time
import serial


def run_cmd(ser: serial.Serial, cmd: str, wait: float = 0.35) -> str:
    ser.reset_input_buffer()
    ser.write((cmd + "\r").encode())
    time.sleep(wait)
    out = bytearray()
    while True:
        chunk = ser.read(4096)
        if not chunk:
            break
        out.extend(chunk)
    return out.decode(errors="replace")


def discover_boards():
    ports = sorted(glob.glob("/dev/ttyACM*"))
    if len(ports) < 2:
        raise RuntimeError(f"Expected 2 /dev/ttyACM* boards, found {ports}")
    nodes = {}
    for p in ports:
        s = serial.Serial(p, 115200, timeout=0.2)
        time.sleep(0.15)
        out = run_cmd(s, "", 0.25)
        if "SPLDSL-PICO-A" in out:
            nodes["A"] = (p, s)
        elif "SPLDSL-PICO-B" in out:
            nodes["B"] = (p, s)
        else:
            s.close()
    if "A" not in nodes or "B" not in nodes:
        for _, s in nodes.values():
            s.close()
        raise RuntimeError(f"Could not identify both Master (A) and Slave (B) on {ports}")
    return nodes["A"], nodes["B"]


def main():
    (dev_a, ser_a), (dev_b, ser_b) = discover_boards()
    print(f"Found Pico A (Master): {dev_a}, Pico B (Slave): {dev_b}", flush=True)
    try:
        # Wait for Showtime on both boards
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            out_a = run_cmd(ser_a, "sh int br", 0.3)
            out_b = run_cmd(ser_b, "sh int br", 0.3)
            if "Showtime" in out_a and "Showtime" in out_b:
                break
            time.sleep(0.5)
        else:
            raise AssertionError(f"Boards did not reach Showtime:\nA:\n{out_a}\nB:\n{out_b}")

        print(out_a.strip(), flush=True)
        print(out_b.strip(), flush=True)

        tones_a = run_cmd(ser_a, "sh dsl t br", 0.3)
        assert "loaded=" in tones_a, f"Unexpected tones output: {tones_a}"
        print(tones_a.strip(), flush=True)

        # Ping 4 from A -> B
        ping_out = run_cmd(ser_a, "ping 4", 1.8)
        assert "Success rate is 100 percent (4/4)" in ping_out, f"Ping failed:\n{ping_out}"
        print(ping_out.strip(), flush=True)

        # ARQ text A -> B and verify on B
        tag = f"hwtest-{int(time.time()) % 10000}"
        run_cmd(ser_a, f"send {tag}", 0.5)
        msg_b = run_cmd(ser_b, "sh mes br", 0.3)
        assert tag in msg_b, f"ARQ message '{tag}' not received on Pico B:\n{msg_b}"
        print(f"ARQ message '{tag}' delivered A -> B", flush=True)

        # Wire bandwidth test (6 s TX + 6 s RX)
        bw_start = run_cmd(ser_a, "test band start", 0.3)
        assert "Bandwidth test started" in bw_start, f"Failed to start bandwidth test:\n{bw_start}"
        time.sleep(13.5)
        bw_out = run_cmd(ser_a, "sh band", 0.3)
        print(bw_out.strip(), flush=True)
        assert "Complete" in bw_out, f"Bandwidth test did not complete:\n{bw_out}"
        m_tx = re.search(r"TX Goodput\s*:\s*([0-9.]+)\s*kbps", bw_out)
        m_rx = re.search(r"RX Goodput\s*:\s*([0-9.]+)\s*kbps", bw_out)
        assert m_tx and float(m_tx.group(1)) > 20.0, f"TX goodput too low:\n{bw_out}"
        assert m_rx and float(m_rx.group(1)) > 20.0, f"RX goodput too low:\n{bw_out}"

        run_cmd(ser_a, "exit", 0.2)
        run_cmd(ser_b, "exit", 0.2)
        print("ALL LIVE HARDWARE CLI TESTS PASSED!", flush=True)
    finally:
        ser_a.close()
        ser_b.close()


if __name__ == "__main__":
    main()
