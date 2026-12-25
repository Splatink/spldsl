# SPLDSL — Mini-ADSL (TDD-DMT / OFDM) Copper Wireline Modem

Dual-core **Mini-ADSL (TDD-DMT / OFDM)** wireline modem (`core/libspldsl`) for **Raspberry Pi Pico 2 W (RP2350, Master, `SPLDSL-RP2350-A`)** and **Pico W (RP2040, Slave, `SPLDSL-RP2040-B`)** (`firmware/pico-sdk/`), with a **Cisco IOS-like USB serial CLI** and desktop channel simulator and unit tests (`sim/`).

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
- **Passive Piezo Buzzer (`GPIO14`, Pin 19, Master board)**:
  - Driven via hardware PWM (slice 7A) on Core 0. Automatically plays real DSL handshake audio during `Dialing` (ETSI/OTE 425 Hz) and `Training` (V.25 2100 Hz + DMT training warble), then goes silent in `Showtime`/`Idle` (and replays automatically on any retrain). When phoned by the Slave via `dial`, rings with the Greek OTE 425 Hz cadence (`1.0 s ON / 4.0 s OFF`).

## Dual-Core & DMT/OFDM Architecture
- **Core 0**: USB CDC **Cisco IOS-like CLI** on **CDC 0** (`"SPLDSL CLI"`), extensible COBS-framed binary sideband on **CDC 1** (`"SPLDSL Data"`, carrying `Voice`, `CallControl`, `StatsSnapshot`, `Text`/`TextAck`, and open type IDs for future images/files), and `GPIO15` status LED.
- **Core 1** (launched via `multicore_launch_core1_with_stack()` with a 24 KB static stack): Real-time Q15 fixed-point TDD-DMT/OFDM modem, DMA-overlapped streaming 32 MHz PIO1 differential Sigma-Delta TX, 500 kS/s round-robin (250 kS/s/wire) differential ADC DMA RX (`48 MHz / 96`, 0 ppm) with early silence stop, 64-point real-valued Q15 FFT/IFFT (via 32-point complex core in SRAM), 12-sample cyclic prefix (48 µs), 1-tap per-subcarrier equalizer, baseband sampling-clock-offset pilot tracking, 15-bit PRBS scrambler, adaptive K=5 soft Viterbi FEC (Rate-1/2 on handshake/low-SNR, Rate-2/3 on mid-SNR, Rate-3/4 on high-SNR, Rate-5/6 supported), up to 1024-byte MAC frames, and CRC-16-CCITT.
- **Lock-free SPSC ring buffers (`__dmb()`)** bridge Core 0 ↔ Core 1.
- **ADSL Handshake & Master-Selected PHYs**: `Offline (Idle) → Dialing → Training (low-frequency BPSK + Rate-1/2 channel sounding, per-tone SNR measurement, Master-authoritative line profile & per-tone bit-loading: off / BPSK / QPSK / 16-QAM / 64-QAM across 26 data tones up to 513 kbps raw) → Showtime`, returning cleanly to `Offline` when the wire is unplugged. There is **no automatic PHY picking or fallback**: the default PHY is **DMT**, and the **Master** can explicitly select **Chirp Spread Spectrum (`CSS-SF4`)** (for extreme low-SNR / high-RC lines, `7.8 kbps` raw) or **Direct PIO Digital** (`3.125 Mbps` 8N1 complementary differential UART-framed bytes over `pio1`, driving `GPIO26`/`GPIO27` directly at `2 mA` on the line side of the `10 kΩ` DAC resistors to bypass the RC filter and RP2350-E9 for ultra-fast speeds over a clean link) via `dsl phy <dmt|css|digital>`. The Slave automatically detects and locks onto whichever PHY the Master dials with.

## Showtime timing and rate changes

Both boards need matching firmware. The transmitter interpolates each 250 kHz sample into four 1 MHz density values. Second-order error feedback shapes the rounding error at that stage. Each value selects a 32-bit pulse pattern for the 32 MHz PIO output. The sync scan, FFT, and soft Viterbi decoder run from SRAM on both boards.

A 10,240-sample capture lasts 40.96 ms. The MAC reserves 400 samples for capture timing and fits a single frame to the remaining window using the current tone profile and FEC rate. A full 1024-byte frame can carry 1014 speed-test bytes. The Master waits for a reply after TX ends, using three times the measured RTT plus 25 ms, bounded to 65–100 ms by default. An active ADC capture defers retransmission.

The base SNR thresholds for BPSK, QPSK, 16-QAM and 64-QAM are 4, 10, 17 and 24 dB respectively. Training adds the Master's configured target SNR margin (2 dB by default) before any verification backoff. The Master's target SNR margin, max modulation cap, and tone mask are propagated to the Slave during Training and Showtime SRA so link settings configured on the Master apply to both directions. Showtime upgrades require another 2.5 dB of headroom and downgrades allow a 1.5 dB dip. A single burst’s average SNR can differ from the filtered SNR of individual tones.

Both receivers track per-tone SNR. Every 48 received data frames they check for changes with hysteresis. The Slave can request a change using two spare header bytes when there is no text ACK. The Master coordinates a robust BPSK exchange of both tables (when SRA is enabled), also polling after three missing replies. A lost ACK causes the same exchange to repeat before data resumes. Voice stays best effort.

The desktop simulator exercises baseband waveforms and clock drift. The separate transmitter test checks pulse density and error feedback across DMA chunk boundaries. Measure line SNR, TX stalls (`st`), demodulation time (`dmu`), and bidirectional TX/RX goodput on the boards.

## Bandwidth Test & Serial Cisco-like CLI
- **Pico-to-Pico Wire Speedtest**: Connect to either Pico over USB Serial (`test bandwidth start`). Once in **Showtime**, the two Picos run a 12-second bidirectional wire test (6 s TX outbound followed by 6 s RX inbound) directly over the copper line and report both TX and RX goodput (`show bandwidth`).

Connect to either Pico directly with any serial terminal (no host software required):

```bash
screen /dev/ttyACM0 115200
# or: picocom -b 115200 /dev/ttyACM0
```

Press **Enter** (or any printable key) to open the **Cisco IOS-like CLI** (`SPLDSL-RP2350-A#`); type `exit` to close the console session.

- **EXEC & Configuration modes**: `SPLDSL-RP2350-A#` → `configure terminal` → `(config)#` → `interface dsl 0` → `(config-if)#`. Supports prefix abbreviations (`sh int br`, `sh dsl t br`, `conf t`, `wr mem`), multi-level `?` context-sensitive help, `Tab` completion, arrow-key history, `!` comment lines (pasteable `show running-config`), `show interfaces [dsl 0] [brief|counters]`, `show dsl tones [brief] | scope [16|32|64] | spectrum [brief]`, `show bandwidth`, `show messages [brief]`, `show logging [brief|csv]`, `show running-config [brief]`, `show startup-config [brief]`, `show version [brief]`, `write [memory]`, `erase startup-config`, `reboot`, `ping [1-20]`, `send <msg>`, `clear counters|dsl|logging|messages`, `terminal [no] monitor`, and `exit`.
  - **Flash persistence**: `write memory` saves `running-config` (hostname and `dsl 0` profile) to the last 4 KB flash sector (CRC-32 verified and loaded automatically at boot); `show startup-config` inspects it and `erase startup-config` clears it.
  - **Diagnostic `test` suite**: `test bandwidth [start|stop]` (12 s bidirectional wire bandwidth test), `test line` (differential copper-line electrical/SNR qualification check), `test retrain` (timed DMT channel-sounding retrain verification), and `test tones` (per-tone SNR margin & active-carrier check).
  - **Voice calls & codec control**: `call`, `answer`, `hangup`, and `show voice` manage standard call signaling over ARQ (ringing the Master's `GPIO14` piezo with the Greek OTE cadence until answered or hung up). Under `interface dsl 0`, Master configures `voice codec <auto|opus48|opus24|opus12|opus6|codec2-2400|codec2-450>` (`no voice codec` restores `auto`), auto-negotiating with hysteresis from line quality and propagating mid-call overrides without retraining.
  - **Slave-to-Master `dial` (OTE Ring)**: On the Slave in Showtime, `dial` sends an ARQ call over the copper line to ring the Master's `GPIO14` piezo with the Greek OTE ring cadence.
  - **Cisco-style live `monitor`**: `monitor [interface|tones|scope|spectrum|counters]` opens a live-refreshing ANSI monitor updated on every telemetry tick, with interactive hotkeys (`1`–`5` switch views, `r` retrain, `c` clear counters, `q`/`Esc`/`Ctrl-C` exit).
  - **Live `interface dsl 0` line configuration**: `shutdown` / `no shutdown`, `dsl role <master|slave>`, `dsl sra` / `no dsl sra`, `dsl tdd-timeout <50-500>`, `dsl stats-interval <100-2000>`, `default`, and Master-authoritative line profile settings (`dsl phy <dmt|css|digital>` — default `dmt`, no auto-picking; `dsl target-snr-margin <0-12>`, `dsl max-modulation <bpsk|qpsk|16qam|64qam>`, `dsl tone <2-29|all>` / `no dsl tone <2-29>`, `dsl tone-range <first> <last>` — rejected on Slave so only real effective settings are accepted).

### Reading the line measurements

Line attenuation compares the received power shared by both preamble copies with the nominal transmitted tone power. It includes the transmitter, filter, wire and receiver. Estimated line length is derived from excess attenuation above the ~5.1 dB bench front-end baseline assuming ~6.5 dB/km for 0.5 mm (24 AWG) twisted pair near 60 kHz (shown in `show interfaces`, `monitor interface`, and `test line`). Preamble noise estimates in-band RMS disagreement between the copies, including switching ripple and timing effects. The quiet floor uses the least variable 16-sample window in a capture. RX error rate counts rejected captures, including sync failures, and excludes missed triggers.

The original 214-byte telemetry packet is still readable. New firmware appends 16 bytes for attenuation, preamble noise and TX and demodulation times. The desktop diagnostic `build/sim/pdm_sweep` runs the firmware pulse generator through a one-pole 10 kΩ RC model, then sweeps ADC sampling phase and clock offset without adding cable noise. Capacitance is the total at the shared node. This model omits ADC aperture and nonlinearity, GPIO jitter and supply noise.

## Host Companion (`spldsl`) & Extensible Data Sideband

Each Pico enumerates as a composite **dual-CDC USB device**:
- **CDC 0 (`"SPLDSL CLI"`)**: Cisco IOS-like serial console (`screen`/`picocom` stays usable during active calls).
- **CDC 1 (`"SPLDSL Data"`)**: General-purpose **COBS-framed** (`0x00`-delimited) binary packet channel where every packet starts with a 1-byte `BleMsgType` (or `0xA6` for `StatsSnapshot`), leaving `0x08..0x7F` open for future image, file, or custom datagram modules via the shared `host/common/serial_link.{hpp,cpp}` library (`spldsl_host_link`).

`spldsl` is the native **GTK4 / libadwaita** host companion for CDC 1 (using native **PipeWire** `libpipewire-0.3` for 48 kHz mono audio, streams connected only during active calls). It organizes features into extensible tabs:
- **Voice**: Compact auto-discovered CDC-1 port selector (`SPLDSL …7938 (ttyACM3)`), Refresh, Connect/Disconnect, Call / Answer / Hang Up buttons, incoming-call banner, active codec & policy display, and live PipeWire mic/speaker level meters.
- **Messages**: Reliable ARQ text messaging with delivery status.
- **Files**: Reliable stop-and-wait file transfer over `BleMsgType::BulkData` / `BulkAck` (`0x08` / `0x09`) with native file picker, progress bar, speed readout, Cancel, CRC-32 verification, and automatic save to `~/Downloads/SPLDSL`.
- **Line**: Live DSL telemetry and per-tone SNR / bit-loading chart (`T02..T29`).

```bash
# Built automatically with the root CMake project when libopus, libpipewire-0.3, and libadwaita-1 are installed
./build/host/spldsl
# Optional auto-connect / PipeWire node targeting:
./build/host/spldsl --port /dev/ttyACM1 --input-node <name> --output-node <name>
```

> In `CSS-SF4` fallback mode (`PhyCss::kMaxPayloadBytes = 14`), `Codec2 450 bps` uses a compact 2-byte voice subheader (`[mode][seq]`, implicit 5-byte payload for two 18-bit / 40 ms frames = 80 ms) so full-duplex speech fits in `7 + 2 + 5 = 14` bytes.

## Tests

From the repository root, run the native C++ test suites (`test_phy_tiers`, `test_e2e_modem`, `test_mac`, `test_sigma_delta`, `test_serial_console`):

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

For live hardware verification, connect both wired boards over USB, flash the firmware, close any open serial terminals, and run:

```bash
python -m venv /tmp/spldsl-serial
/tmp/spldsl-serial/bin/python -m pip install pyserial
/tmp/spldsl-serial/bin/python firmware/pico-sdk/tests/hw_cli_test.py
```

## Building & Flashing

### Node A — Pico 2 W (RP2350, Master, `SPLDSL-RP2350-A`)
```bash
cd firmware/pico-sdk
cmake -B build-rp2350 -DPICO_BOARD=pico2_w -DSPLDSL_NODE_ROLE=MASTER
cmake --build build-rp2350 -j
# Copy build-rp2350/spldsl_pico.uf2 to the RP2350 drive
```

### Node B — Pico W (RP2040, Slave, `SPLDSL-RP2040-B`)
```bash
cd firmware/pico-sdk
cmake -B build-rp2040 -DPICO_BOARD=pico_w -DSPLDSL_NODE_ROLE=SLAVE
cmake --build build-rp2040 -j
# Copy build-rp2040/spldsl_pico.uf2 to the RPI-RP2 drive
```
