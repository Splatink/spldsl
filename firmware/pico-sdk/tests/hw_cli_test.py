"""Live hardware verification for two wired SPLDSL Pico boards over USB CLI.

Requires pyserial. Close any open serial terminals on the boards before running.
Verifies Showtime lock on both boards, `show interfaces brief`, `show dsl tones brief`,
`test line`, `test tones`, `test dsl ping 4` (dedicated G.992.2 ATM echo probes that must
not appear as chat on the peer), bidirectional ARQ `send`/`show messages` including a full
64-byte fragmented message, and the Pico-to-Pico wire bandwidth test
(`test bandwidth start` / `show bandwidth`, full-duplex on both boards).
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
    ports = sorted(glob.glob("/dev/serial/by-id/*SPLDSL*"))
    if len(ports) < 2:
        raise RuntimeError(f"Expected 2 SPLDSL USB boards, found {ports}")
    nodes = {}
    for p in ports:
        s = serial.Serial(p, 115200, timeout=0.2)
        time.sleep(0.15)
        out = run_cmd(s, "", 0.25)
        if ", Master)" in out:
            nodes["A"] = (p, s)
        elif ", Slave)" in out:
            nodes["B"] = (p, s)
        else:
            s.close()
    if "A" not in nodes or "B" not in nodes:
        for _, s in nodes.values():
            s.close()
        raise RuntimeError(f"Could not identify both Master (A) and Slave (B) on {ports}")
    return nodes["A"], nodes["B"]


def check_console(ser):
    def check(cmd, expected):
        out = run_cmd(ser, cmd, 0.1)
        if expected != "Invalid input":
            assert "Invalid input" not in out and "Incomplete command" not in out, out
        assert expected in out, f"{cmd!r} expected {expected!r}, got {out!r}"
        return out

    check("sh priv", "level is 1")
    check("conf t", "Invalid input")
    check("en", "#")
    check("sh priv", "level is 15")
    check("term len 3", "#")
    check("sh run", "--More--")
    check("q", "#")
    check("term len 0", "#")
    check("sh run | i ^interface", "interface DSL0")
    check("sh run int d0", "interface DSL0")
    check("ping 10.0.0.1", "Invalid input")
    check("test dsl ping 1junk", "Invalid input")
    check("conf t", "(config)#")
    check("hostname ?\x15", "WORD")
    check("int d0\r\n!\r\ndo sh int br", "DSL0")
    check("end", "#")
    check("copy run start\r\n\x03", "Destination filename")
    check("disable", ">")
    check("en", "#")
    print(f"{ser.port}: EXEC, help, paging, filters, config navigation and cancel passed", flush=True)


def main():
    (dev_a, ser_a), (dev_b, ser_b) = discover_boards()
    print(f"Found Pico A (Master): {dev_a}, Pico B (Slave): {dev_b}", flush=True)
    try:
        check_console(ser_a)
        check_console(ser_b)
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

        for cmd in ("test line", "test tones"):
            result = run_cmd(ser_a, cmd)
            assert re.search(r"Result: (PASS|WARN)", result), result
            print(result.strip(), flush=True)

        # Ping 4 from A -> B over the dedicated G.992.2 ATM echo path.
        ping_out = run_cmd(ser_a, "test dsl ping 4", 1.8)
        assert "Success rate is 100 percent (4/4)" in ping_out, f"Ping failed:\n{ping_out}"
        print(ping_out.strip(), flush=True)
        # Echo probes are answered by the peer's transceiver and must never show up as
        # chat messages on the peer.
        msg_b_ping = run_cmd(ser_b, "sh mes br", 0.3)
        assert "PING" not in msg_b_ping, f"Ping probes leaked into peer chat:\n{msg_b_ping}"

        # ARQ text A -> B and verify on B
        tag = f"hwtest-{int(time.time()) % 10000}"
        run_cmd(ser_a, f"send {tag}", 0.5)
        msg_b = run_cmd(ser_b, "sh mes br", 0.3)
        assert tag in msg_b, f"ARQ message '{tag}' not received on Pico B:\n{msg_b}"
        print(f"ARQ message '{tag}' delivered A -> B", flush=True)

        # A full 64-byte message is fragmented across two ATM cells and reassembled on B.
        tag64 = "hw64-" + "Z" * 58
        assert len(tag64) == 64
        run_cmd(ser_a, f"send {tag64}", 0.5)
        msg_b64 = run_cmd(ser_b, "sh mes br", 0.3)
        assert tag64 in msg_b64, f"64-byte ARQ message not received intact on Pico B:\n{msg_b64}"
        print(f"64-byte ARQ message delivered A -> B", flush=True)

        reply = f"reply-{tag}"
        run_cmd(ser_b, f"send {reply}", 0.5)
        assert reply in run_cmd(ser_a, "sh mes br"), "Return ARQ message missing"
        print(f"ARQ message '{reply}' delivered B -> A", flush=True)

        # Wire bandwidth test (12 s full-duplex: both directions run for the whole test).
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
        # The peer joined via the SpeedCtl cell and must report the same completed test.
        bw_b = run_cmd(ser_b, "sh band", 0.3)
        print(bw_b.strip(), flush=True)
        assert "Complete" in bw_b, f"Peer bandwidth test did not complete:\n{bw_b}"

        run_cmd(ser_a, "exit", 0.2)
        run_cmd(ser_b, "exit", 0.2)
        print("ALL LIVE HARDWARE CLI TESTS PASSED!", flush=True)
    finally:
        ser_a.close()
        ser_b.close()


if __name__ == "__main__":
    main()
