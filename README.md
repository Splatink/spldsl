# SPLDSL — Mini-ADSL (TDD-DMT / OFDM) Copper Wireline Modem

Dual-core **Mini-ADSL (TDD-DMT / OFDM)** wireline modem (`core/libspldsl`) for **Raspberry Pi Pico W (RP2040, Master, `SPLDSL-PICO-A`)** and **Pico 2 W (RP2350, Slave, `SPLDSL-PICO-B`)** (`firmware/pico-sdk/`), desktop channel simulator and unit tests (`sim/`), and **Web Serial (USB)** ADSL analyzer with live per-tone SNR, bit-loading, Pico-to-Pico wire speedtest, ARQ chat, and Opus audio/file streaming (`web/`).

## Hardware Wiring (Both Boards — Differential TDD)
- **TX+ / TX−**:
  - `GPIO20` (Pin 26, `TX+`) → `10 kΩ` resistor → local **`Line+`** node → `2× 22 pF` (44 pF) → `GND`
  - `GPIO21` (Pin 27, `TX-`) → `10 kΩ` resistor → local **`Line-`** node → `2× 22 pF` (44 pF) → `GND`
  - Driven in exact lockstep by a 32.000 MHz DMA-fed **PIO1 complementary 1-bit Sigma-Delta DAC** (`out pins, 2`, OSR = 128 at 250 kHz baseband, 0 ppm on RP2040 & RP2350); both TX pins switch to **High-Z** during RX.
- **RX+ / RX−**:
  - `GPIO26` (Pin 31, `ADC0`) connected directly to the local **`Line+`** node.
  - `GPIO27` (Pin 32, `ADC1`) connected directly to the local **`Line-`** node.
  - Sampled in hardware round-robin ADC DMA at **500.000 kS/s** (`48 MHz / 96`, 250.000 kS/s per wire, 0 ppm) and combined differentially (`2048 + (ADC0 - ADC1) / 2`) with early silence stop.
- **Twisted Pair & Ground**: Connect Pico A `Line+` ↔ Pico B `Line+`, Pico A `Line-` ↔ Pico B `Line-` (with optional matched inline series resistors on both wires to simulate cable loss), plus shared `GND`.
- **Status LED (`GPIO15`, Pin 20)**:
  - **Offline** (`Idle`): off
  - **Dialing**: slow blink (1 Hz)
  - **Training**: fast blink (5 Hz)
  - **Showtime**: solid on

## Dual-Core & DMT/OFDM Architecture
- **Core 0**: USB CDC host bridge (SLIP-framed **Web Serial** and **Cisco IOS-like CLI**) and `GPIO15` status LED.
- **Core 1** (launched via `multicore_launch_core1_with_stack()` with a 24 KB static stack): Real-time Q15 fixed-point TDD-DMT/OFDM modem, DMA-overlapped streaming 32 MHz PIO1 differential Sigma-Delta TX, 500 kS/s round-robin (250 kS/s/wire) differential ADC DMA RX (`48 MHz / 96`, 0 ppm) with early silence stop, 64-point real-valued Q15 FFT/IFFT (via 32-point complex core in SRAM), 12-sample cyclic prefix (48 µs), 1-tap per-subcarrier equalizer, baseband sampling-clock-offset pilot tracking, 15-bit PRBS scrambler, adaptive K=5 soft Viterbi FEC (Rate-1/2 on handshake/low-SNR, Rate-2/3 on mid-SNR, Rate-3/4 on high-SNR, Rate-5/6 supported), up to 1024-byte MAC frames, and CRC-16-CCITT.
- **Lock-free SPSC ring buffers (`__dmb()`)** bridge Core 0 ↔ Core 1.
- **ADSL Handshake**: `Offline (Idle) → Dialing → Training (low-frequency BPSK + Rate-1/2 channel sounding, per-tone SNR measurement, Master-authoritative line profile & per-tone bit-loading: off / BPSK / QPSK / 16-QAM / 64-QAM across 26 data tones up to 513 kbps raw) → Showtime`, returning cleanly to `Offline` when the wire is unplugged.

## Showtime timing and rate changes

Both boards need matching firmware. The transmitter interpolates each 250 kHz sample into four 1 MHz density values. Second-order error feedback shapes the rounding error at that stage. Each value selects a 32-bit pulse pattern for the 32 MHz PIO output. The sync scan, FFT, and soft Viterbi decoder run from SRAM on both boards.

A 10,240-sample capture lasts 40.96 ms. The MAC reserves 400 samples for capture timing and fits a single frame to the remaining window using the current tone profile and FEC rate. A full 1024-byte frame can carry 1014 speed-test bytes. The Master waits for a reply after TX ends, using three times the measured RTT plus 25 ms, bounded to 65–100 ms by default. An active ADC capture defers retransmission.

The base SNR thresholds for BPSK, QPSK, 16-QAM and 64-QAM are 4, 10, 17 and 24 dB respectively. Training adds the Master's configured target SNR margin (2 dB by default) before any verification backoff. The Master's target SNR margin, max modulation cap, and tone mask are propagated to the Slave during Training and Showtime SRA so link settings configured on the Master apply to both directions. Showtime upgrades require another 2.5 dB of headroom and downgrades allow a 1.5 dB dip. A single burst’s average SNR can differ from the filtered SNR of individual tones.

Both receivers track per-tone SNR. Every 48 received data frames they check for changes with hysteresis. The Slave can request a change using two spare header bytes when there is no text ACK. The Master coordinates a robust BPSK exchange of both tables (when SRA is enabled), also polling after three missing replies. A lost ACK causes the same exchange to repeat before data resumes. Voice stays best effort.

The desktop simulator exercises baseband waveforms and clock drift. The separate transmitter test checks pulse density and error feedback across DMA chunk boundaries. Measure line SNR, TX stalls (`st`), demodulation time (`dmu`), and bidirectional TX/RX goodput on the boards.

## Bandwidth Test & Audio Streaming
- **Pico-to-Pico Wire Speedtest**: Connect to either Pico over USB Serial in the web app (`web/`) or via the serial CLI (`speedtest start`). Once in **Showtime**, the two Picos run a 12-second bidirectional wire test (6 s TX outbound followed by 6 s RX inbound) directly over the copper line and report both TX and RX goodput.
- **Audio & Voice**: Powered by WebCodecs **Opus** (`Auto`, `Opus 6k`, `Opus 12k`, `Opus 24k`, `Opus 48k`). Supports **Hold to talk**, **Open mic**, and **Pick audio file → Stream** to play any local `.mp3`/`.wav`/`.ogg`/`.m4a` file directly over the copper line.

Auto selects 48 kbps stereo at 300 kbps raw TX and above, 24 kbps mono at 150 kbps and above, 12 kbps mono at 55 kbps and above, and 6 kbps mono below that. The 48 kbps stereo profile sends 120-byte constant-rate packets every 20 ms (up to two coalesced per MAC burst), while the 24 kbps profile sends one 180-byte constant-rate packet every 60 ms. Frames up to 256 bytes use rate-1/2 FEC for extra protection. Larger frames use the negotiated profile’s coding rate. Raw link speed alone cannot guarantee continuous delivery, especially with traffic in both directions.

### Using the line monitor

Run `npm ci` and `npm run dev` in `web/`, then open the localhost URL in Chrome or Edge. Select **Connect Pico** and choose the USB serial port. Measurements appear when the modem reaches **Showtime**.

**Monitor** displays wire voltage and tone loading. The scope shows the first 16, 32 or 64 samples of each downsampled capture. The firmware does not report sample spacing, so the horizontal axis shows sample indices. Pause the trace to inspect a capture with the pointer or arrow keys. **Diagnostics** shows line and transport measurements. **Event log** records session events and exports them as CSV.

### Serial Cisco-like CLI

Connect to either Pico directly with any serial terminal (no browser or host software required):

```bash
screen /dev/ttyACM0 115200
# or: picocom -b 115200 /dev/ttyACM0
```

Boards boot in binary **SLIP** mode so Web Serial and `serial_roundtrip.py` work unchanged. Pressing **Enter** (or any printable key) switches the USB CDC session directly to the **Cisco-like CLI** (`SPLDSL-PICO-A#`); receiving a valid SLIP TX frame (or typing `slip` / `exit`) returns to SLIP mode.

- **EXEC & Configuration modes**: `SPLDSL-PICO-A#` → `configure terminal` → `(config)#` → `interface dsl 0` → `(config-if)#`. Supports prefix abbreviations (`sh int dsl 0`, `sh dsl t`, `conf t`), `?` context-sensitive help, `Tab` completion, arrow-key history, `show status|interface dsl 0|dsl tones|dsl scope|dsl spectrum|speedtest|messages|logging [csv]|counters|running-config|version`, `retrain`, `speedtest [start|stop]` (6 s TX + 6 s RX bidirectional wire test), `send <msg>`, `clear counters|logging|messages|dsl line`, `terminal monitor`, and `slip` to return to Web Serial.
  - **Diagnostic `test` suite**: `test line` (differential copper-line electrical/SNR qualification check), `test tones` (per-tone SNR margin & active-carrier check), `test ping [1-20]` (ARQ round-trip echo test over the copper line), `test retrain` (timed DMT channel-sounding retrain verification), and `test bandwidth [start|stop]`.
  - **Cisco-style live `monitor`**: `monitor [interface|dsl|tones|scope|spectrum|counters]` opens a live-refreshing ANSI monitor updated on every telemetry tick, with interactive hotkeys (`1`–`5` switch views, `r` retrain, `c` clear counters, `q`/`Esc`/`Ctrl-C` exit).
  - **Live `interface dsl 0` line configuration** (Master-authoritative across the link): `shutdown` / `no shutdown`, `dsl role <master|slave>`, `dsl target-snr-margin <0-12>`, `dsl max-modulation <bpsk|qpsk|16qam|64qam>`, `dsl sra` / `no dsl sra`, `dsl tone <2-29|all>` / `no dsl tone <2-29>`, `dsl tone-range <first> <last>`, `dsl tdd-timeout <50-500>`, `dsl stats-interval <100-2000>`, and `default`.

### Reading the line measurements

Line attenuation compares the received power shared by both preamble copies with the nominal transmitted tone power. It includes the transmitter, filter, wire and receiver. Preamble noise estimates in-band RMS disagreement between the copies, including switching ripple and timing effects. The quiet floor uses the least variable 16-sample window in a capture. RX error rate counts rejected captures, including sync failures, and excludes missed triggers.

The original 214-byte telemetry packet is still readable. New firmware appends 16 bytes for attenuation, preamble noise and TX and demodulation times. The desktop diagnostic `build/sim/pdm_sweep` runs the firmware pulse generator through a one-pole 10 kΩ RC model, then sweeps ADC sampling phase and clock offset without adding cable noise. Capacitance is the total at the shared node. This model omits ADC aperture and nonlinearity, GPIO jitter and supply noise.

## Tests

From the repository root, run the native C++ test suites (`test_phy_tiers`, `test_e2e_modem`, `test_mac`, `test_sigma_delta`, `test_serial_console`) and browser tests:

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
(cd web && npm ci && npm test && npm run build)
```

For live hardware verification, connect both wired boards over USB, flash the firmware, close browser Web Serial tabs, and run:

```bash
python -m venv /tmp/spldsl-serial
/tmp/spldsl-serial/bin/python -m pip install pyserial
/tmp/spldsl-serial/bin/python firmware/pico-sdk/tests/serial_roundtrip.py --stream --bitrate 24
```

## Building & Flashing

### Node A — Pico W (RP2040, Master, `SPLDSL-PICO-A`)
```bash
cd firmware/pico-sdk
cmake -B build-rp2040 -DPICO_BOARD=pico_w -DSPLDSL_NODE_ROLE=MASTER
cmake --build build-rp2040 -j
# Copy build-rp2040/spldsl_pico.uf2 to the RPI-RP2 drive
```

### Node B — Pico 2 W (RP2350, Slave, `SPLDSL-PICO-B`)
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
Open two Chrome/Edge tabs at `http://localhost:5173`, click **Connect Pico (USB)**, and pick Pico A and Pico B.
