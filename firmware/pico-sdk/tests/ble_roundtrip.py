"""Run with two wired SPLDSL boards and a free Bluetooth adapter.

Install bleak in a virtual environment. This actively changes tiers and sends
test data in both directions. Disconnect browser clients before running.
"""
import argparse
import asyncio
from collections import Counter
import secrets
import time

from bleak import BleakClient, BleakScanner

TX, RX, STATS = [f"7e57000{i}-5b1d-4d51-a100-000000000001" for i in (2, 3, 4)]


async def wait_until(predicate, timeout, description):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError(description)
        await asyncio.sleep(0.05)


async def measure_stream(sender, packets, tier):
    # The browser produces one 8-byte LPC frame every 50 ms. Use sequence
    # markers as payload so coalesced notifications can be checked for loss.
    packets.clear()
    start = time.monotonic()
    for seq in range(100):
        packet = bytes([3, 2, seq]) + bytes([seq]) * 8
        await sender.write_gatt_char(TX, packet, response=False)
        await asyncio.sleep(max(0, start + (seq + 1) * 0.05 - time.monotonic()))
    await asyncio.sleep(3)  # Drain the bounded firmware voice queue.
    received = []
    for (node, packet), count in packets.items():
        if node != 1 or packet[:2] != bytes([3, 2]) or (len(packet) - 3) % 8:
            raise AssertionError("Unexpected packet during voice load test")
        for offset in range(3, len(packet), 8):
            seq = packet[offset]
            if packet[offset:offset+8] != bytes([seq]) * 8 or seq >= 100:
                raise AssertionError("Damaged voice payload")
            received.extend([seq] * count)
    if len(received) != len(set(received)):
        raise AssertionError("Duplicate voice frames")
    print(f"Tier {tier} delivered {len(received)}/100 voice frames", flush=True)
    return len(received)


async def main(stream):
    devices = await BleakScanner.discover(timeout=5)
    nodes = []
    for name in ("SPLDSL-PICO-A", "SPLDSL-PICO-B"):
        matches = [d for d in devices if d.name == name]
        if len(matches) != 1:
            raise RuntimeError(f"Expected one {name}, found {len(matches)}")
        nodes.append(matches[0])

    latest = {}
    packets = Counter()

    def receiver(node):
        def receive(characteristic, data):
            if characteristic.uuid == STATS:
                if len(data) == 214 and data[0] == 0xA5:
                    latest[node] = tuple(data[1:3])
            else:
                packets[node, bytes(data)] += 1
        return receive

    async with BleakClient(nodes[0]) as a, BleakClient(nodes[1]) as b:
        clients = [a, b]
        for i, client in enumerate(clients):
            await client.start_notify(RX, receiver(i))
            await client.start_notify(STATS, receiver(i))
        await wait_until(lambda: len(latest) == 2, 8, "Missing 214-byte telemetry")
        original = [latest[i][1] for i in range(2)]

        async def configure(tiers):
            for i in (1, 0):
                await clients[i].write_gatt_char(TX, bytes([4, tiers[i], 0]), response=True)

        seq = secrets.randbelow(1024)
        rates = {}
        try:
            for tier in (3, 2, 1, 3):
                start = time.monotonic()
                latest.clear()
                await configure([tier, tier])
                await wait_until(lambda: all(latest.get(i) == (3, tier) for i in range(2)),
                                 12, f"Tier {tier} failed to reach Showtime")
                locked = time.monotonic()
                packets.clear()
                expected = Counter()
                for i, client in enumerate(clients):
                    seq = (seq + 1) % 1024
                    tag = seq.to_bytes(2, "little")
                    prefix = bytes([65 + i])
                    payload = prefix + ("測試🌍".encode() * 6 + b"END" if tier > 1 else b"SOS")
                    text = b"\x01" + tag + payload
                    await client.write_gatt_char(TX, text, response=True)
                    expected[1 - i, text] += 1
                    expected[i, b"\x02" + tag] += 1
                    if tier > 1:
                        voice = b"\x03\x02" + prefix + bytes(8)
                        await client.write_gatt_char(TX, voice, response=True)
                        expected[1 - i, voice] += 1
                await wait_until(lambda: not (expected - packets), 15,
                                 f"Tier {tier} missing text, ACK or voice")
                await asyncio.sleep(0.5)
                if packets != expected:
                    raise AssertionError(f"Unexpected notifications: {packets - expected}")
                print(f"Tier {tier} passed, locked in {locked-start:.2f}s, "
                      f"{sum(packets.values())} notifications in {time.monotonic()-locked:.2f}s",
                      flush=True)
                if stream and tier in (2, 3) and tier not in rates:
                    rates[tier] = await measure_stream(a, packets, tier)
        finally:
            await configure(original)
        if any(count != 100 for count in rates.values()):
            raise AssertionError(f"Sustained voice loss, received per 100 frames: {rates}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stream", action="store_true", help="Require lossless 20 fps voice delivery")
    asyncio.run(main(parser.parse_args().stream))
