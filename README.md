# SPLDSL — Single-Wire Digital Line Protocol over Copper & Fences

Custom digital wireline modem (`core/libspldsl`), PIO firmware for **Raspberry Pi Pico W (RP2040)** and **Pico 2 W (RP2350)** (`firmware/pico-sdk/`), desktop channel simulator/tests (`sim/`), and **Web Bluetooth** analyzer with a bandwidth test (`web/`).

## Hardware Wiring (Zero External Components)
- **Pico W `GPIO26`** ↔ **Pico 2 W `GPIO26`** (single signal wire / fence)
- **Pico W `GND`** ↔ **Pico 2 W `GND`** (return wire or earth ground)

## Architecture
- The main loop handles the modem, USB diagnostics and BLE queues. BTstack runs in the background. PIO transmits at 32 kHz and a single edge-triggered ADC DMA buffer captures replies at 32 kHz.
- Both nodes must select the same tier.
  - **Tier 3** uses Manchester encoding at 8 kbps raw.
  - **Tier 2** uses square-wave 4-FSK and Goertzel detection at 4 kbps raw.
  - **Tier 1** uses 15-chip DSSS at about 2.13 kbps raw and carries text only.
- Browser speech is temporarily disabled because continuous speech loses frames on the bench setup. To re-enable the existing controls, microphone and playback, set `speechEnabled` to `true` in `web/src/main.ts` and rebuild. The firmware still supports voice packets.

## Bandwidth test

Connect to either Pico in the web app. Once the link shows **Showtime**, select **Start test**. The meter shows the average upload rate from this browser to the other Pico. Select **Stop test** to cancel. To measure the other direction, connect to the opposite Pico and start a separate run.

The test divides the number of acknowledged payload bits by 12 seconds. It includes time spent on Bluetooth, coding, retries and turnaround. The raw modulation rate is displayed separately. The test uses the existing reliable text channel and needs no firmware update or second browser. If a browser is open at the far end, use the updated frontend there too so it filters test packets from chat.

Each probe fills one fragment (24, 11 or 1 payload bytes on tiers 3, 2 or 1). The browser keeps at most two probes outstanding. It ignores duplicate, unrelated and late acknowledgments. Local chat and tier changes pause during a run. After measurement the meter allows up to three seconds for outstanding probes to clear before another test or tier change. Other traffic on the wire can affect the result.

## Tests

From the repository root, run the native simulator and browser logic tests.

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
(cd web && npm ci && npm test && npm run build)
```

For the hardware test, connect both boards as described above, flash the corresponding firmware, and disconnect other BLE clients. The script selects tiers 3, 2, 1 and 3 again, checks 214-byte telemetry and sends test messages in both directions. It checks voice packets on tiers 2 and 3 and restores the original tiers on exit.

```bash
python -m venv /tmp/spldsl-ble
/tmp/spldsl-ble/bin/python -m pip install bleak
/tmp/spldsl-ble/bin/python firmware/pico-sdk/tests/ble_roundtrip.py
```

Add `--stream` to send 100 numbered test frames from A to B at 20 frames per second on each voice-capable tier. This check exits with a failure if any frames are missing. It measures packet delivery without using a microphone or speaker.

## Building & Flashing

### Node A — Pico W (RP2040, Master, BLE: `SPLDSL-PICO-A`)
```bash
cd firmware/pico-sdk
cmake -B build-rp2040 -DPICO_BOARD=pico_w -DSPLDSL_NODE_ROLE=MASTER
cmake --build build-rp2040 -j
# Copy build-rp2040/spldsl_pico.uf2 to the RPI-RP2 drive
```

### Node B — Pico 2 W (RP2350, Slave, BLE: `SPLDSL-PICO-B`)
```bash
cd firmware/pico-sdk
cmake -B build-rp2350 -DPICO_BOARD=pico2_w -DSPLDSL_NODE_ROLE=SLAVE
cmake --build build-rp2350 -j
# Copy build-rp2350/spldsl_pico.uf2 to the RP2350 drive
```

### Web Frontend
```bash
cd web && npm install && npm run dev
```
Open two Chrome tabs at `http://localhost:5173` and connect to `SPLDSL-PICO-A` and `SPLDSL-PICO-B`.
