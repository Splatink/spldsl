# SPLDSL — Experimental ITU-T G.992.2 (G.lite) Branch

> **Experimental Branch (`experimental/g992-2-glite`)**: This branch replaces the custom TDD Splat-DSL air interface on the Pico boards with a full-duplex **ITU-T G.994.1 (G.hs) + ITU-T G.992.2 (G.lite Annex A)** modem (`core/src/g994_1.cpp`, `core/src/g992_2_phy.cpp`, `core/src/g992_2_modem.cpp`, `firmware/pico-sdk/src/pico_fdd_hal.cpp`) designed to run on the **existing unmodified Pico analog front-end** (`GPIO20/21` → `10 kΩ / 22 pF` → `X+/X- (ADC0/1)` → `10 kΩ / 22 pF` → `Line+/Line-`) and interoperate with both **Pico 2 W (RP2350, ATU-C)** ↔ **Pico W (RP2040, ATU-R)** and a real **Cisco 877** (`dsl operating-mode g-lite` / `auto`).

## ITU-T G.994.1 + G.992.2 (G.lite Annex A) Architecture

- **System Clock (`110.400 MHz` exact, 0 ppm)**: Both RP2350 and RP2040 run `clk_sys` at `110.400 MHz` (`12 MHz XOSC × 92 / 10`), keeping `pll_usb` at `48.000 MHz` exact for TinyUSB CDC and `clk_adc`.
- **Full-Duplex Hardware-Ring DMA (`PicoFddHal`)**:
  - **ATU-C (RP2350 Master, Downstream TX)**: `1.104 MHz` baseband (`256`-point real IFFT, `CP = 16`, `272` samples/symbol = `4058.8235 sym/s`, tones `32..127`, Pilot = Tone `64` at `276.0 kHz`), driven via `PIO1` at `22.080 MHz` (`clkdiv = 5`, `20` complementary bit-pairs/sample, 2nd-order noise shaping) from an `8 KB` hardware-wrapped DMA ring.
  - **ATU-R (RP2040 Slave, Upstream TX)**: `276.000 kHz` baseband (`64`-point real IFFT in Q15 SRAM, `CP = 4`, `68` samples/symbol = `4058.8235 sym/s`, tones `7..31`, Pilot = Tone `16` at `69.0 kHz`), driven via `PIO1` at `13.800 MHz` (`clkdiv = 8`, `50` complementary bit-pairs/sample).
  - **Simultaneous ADC0 RX**: `512 B` hardware-wrapped DMA ring from `48.000 MHz` `clk_adc`: `276.000 kHz` (`-5.8 ppm`) for all G.992.2 DMT symbols (and ATU-C G.994.1), and `480.000 kHz` (`0 ppm`) during G.994.1 on RP2040 ATU-R so all three downstream A43 carriers (`40, 56, 64`) separate cleanly without aliasing collision.
  - **RP2040 Zone-2 Sub-Nyquist Downstream Reception**: RP2040 samples downstream at `276 kHz` (Zone 2 maps tones `33..63` to bins `31..1`). During `C-MEDLEY`, a 3-zone orthogonal PRBS NLMS estimator separates Zones 2/3/4 to measure true per-tone SNR, and `R-B&G` assigns bits to tones `33..63` (`b_i = 0` on `65..127`), making Showtime 100% alias-free on RP2040 while RP2350 ATU-C still supports full `32..127` downstream tones for a real **Cisco 877**!
  - **Time-Domain Echo Cancellation (`TimeEchoCanceller`)**: 8-tap Q15 integer NLMS FIR cancels simultaneous local TX leakage at `X+` (`75%` local TX + `25%` remote TX on the bench RC divider) during dedicated `Pilot1` half-duplex training windows, then freezes weights for Showtime.
- **Protocol Stack**:
  - **ITU-T G.994.1 (G.hs)**: Carrier set **A43** (`9, 17, 25` upstream; `40, 56, 64` downstream), `4000 baud` DBPSK, HDLC (`0x7E` flags, `0x81` GALF, bit stuffing, CRC-16-CCITT), `R-TONES-REQ` → `C-TONES` → `R-SILENT1` → `R-TONE1` → `C-GALF1` → `R-FLAG1` → `C-FLAG1` → `CLR` → `CL` → `ACK(1)` → `MS (G.992.2 Annex A)` → `ACK(1)`.
  - **ITU-T G.992.2 Initialization & Showtime**: `QUIET2` → `PILOT1` → `REVERB1` → `SEGUE1` (10-symbol boundary sync) → `RATES1` → `MSG1` → `MEDLEY` (512 symbols) → `SEGUE2` → `RATES2` → `MSG2` → `B&G` → `SEGUE3` → **Showtime** (`68` data symbols + `1` sync symbol = `69`-symbol `17.000 ms` superframes, `1 + x^18 + x^23` scrambler, QAM `2..8` bits/tone, Reed-Solomon `GF(2^8)/0x11D` with Berlekamp-Massey/Chien/Forney correction, superframe CRC-8).
  - **ITU-T I.432.1 ATM TC Sublayer**: `53`-byte ATM cells, HEC `x^8 + x^2 + x + 1` XOR `0x55`, idle cells (`00 00 00 01 52`), `x^43 + 1` self-synchronizing payload scrambler, `HUNT → PRESYNC → SYNC` delineation. Pico-to-Pico CLI text/ping/speedtest ride on standard PVC `VPI=0, VCI=35`.
- **Connecting to a Real Cisco 877**: Configure `interface ATM0` with `dsl operating-mode g-lite` (or `auto`) and connect `Line+`/`Line-` to the RJ11 center pair (pins 3 & 4). Note that a Cisco 877 presents a `100 Ω` AC-coupled hybrid impedance; through the Pico's bench `10 kΩ + 10 kΩ` series resistors that is ~`-46 dB` (~`-36 dBm`, within ADSL receiver sensitivity), and lower series resistors (e.g. `470 Ω`–`1 kΩ` with DC-blocking caps) will further improve SNR margin if needed.

---

# SPLDSL (Splat-DSL) Copper Wireline Modem

SPLDSL is a custom dual-core **TDD-DMT / OFDM** wireline modem (`core/libspldsl`) for **Raspberry Pi Pico 2 W (RP2350, Master, `SPLDSL-RP2350-A`)** and **Pico W (RP2040, Slave, `SPLDSL-RP2040-B`)** (`firmware/pico-sdk/`), with a **Cisco IOS-like USB serial CLI** and desktop channel simulator and unit tests (`sim/`).

## Hardware Wiring (Both Boards — Differential TDD)
- **Power Decoupling**: `100 nF` (`104`) ceramic capacitor between `3V3` and `GND` close to each Pico.
- **TX+ / TX− (2-stage passive RC filter, ADC at mid node)**:
  - `GPIO20` (Pin 26, `TX+`) → `10 kΩ` → mid node `X+` (`22 pF` → `GND`, `GPIO26 / ADC0` connected here) → `10 kΩ` → local **`Line+`** node (`22 pF` → `GND`)
  - `GPIO21` (Pin 27, `TX-`) → `10 kΩ` → mid node `X-` (`22 pF` → `GND`, `GPIO27 / ADC1` connected here) → `10 kΩ` → local **`Line-`** node (`22 pF` → `GND`)
  - Driven in exact lockstep by a 32.000 MHz DMA-fed **PIO1 complementary 1-bit Sigma-Delta DAC** (`out pins, 2`, `128 MHz / 4` exact integer divider on both RP2040 & RP2350 for zero fractional edge jitter; 2nd-order noise shaping runs at 1 MHz = 4× baseband sample rate feeding 32-bit PDM LUT words = 128 bits/sample); both TX pins switch to **High-Z** during RX, so the incoming signal also passes through the local `10 kΩ / 22 pF` RX anti-alias stage.
- **RX+ / RX−**:
  - `GPIO26` (Pin 31, `ADC0`) connected to the local **`X+`** mid node.
  - `GPIO27` (Pin 32, `ADC1`) connected to the local **`X-`** mid node.
  - Sampled in hardware round-robin ADC DMA at **500.000 kS/s** (`48 MHz / 96`, 250.000 kS/s per wire, 0 ppm) and combined differentially (`2048 + (ADC0 - ADC1) / 2`) with early silence stop.
- **Twisted pair**: Connect Pico A `Line+` to Pico B `Line+` and Pico A `Line−` to Pico B `Line−`. Hardware testing confirmed operation over the pair without a shared ground. For bench testing, try 30 cm twisted leads with optional matched inline series resistors to simulate cable loss.
- **Status LED (`GPIO15`, Pin 20)**:
  - **Offline** (`Idle`): off
  - **Dialing**: slow blink (1 Hz)
  - **Training**: fast blink (5 Hz)
  - **Showtime**: solid on
- **Passive Piezo Buzzer (`GPIO14`, Pin 19, Master board)**:
  - Driven as a 50% duty-cycle PWM square wave (slice 7A, 1 MHz tick) on Core 0 — a square wave is louder on the passive piezo than a shaped sine. Automatically plays real DSL handshake audio during `Dialing` (ETSI/OTE 425 Hz) and `Training` (V.25 2100 Hz + DMT training warble), then goes silent in `Showtime`/`Idle` (and replays automatically on any retrain). When phoned by the Slave via `dial`, rings with the Greek OTE 425 Hz cadence (`1.0 s ON / 4.0 s OFF`).

### How the two-wire link works

The transmitter drives opposite levels on GPIO20 and GPIO21 for every PDM bit. The two wires carry the differential signal and its return. At the receiver, the matched 22 pF capacitors on opposite legs provide an AC path through the receiver’s local ground node. This path does not require a ground wire between boards.

During receive, the TX pins switch to high impedance. The wake detector subtracts ADC1 from ADC0. During burst reception, the firmware also compensates for the 2 µs sampling offset before subtraction. A steady voltage offset common to both inputs cancels as long as neither ADC clips.

If wake detection fails, check both raw ADC readings during the peer’s chirp for clipping near 0 or 4095. The native `test_common_mode_wake` models how clipping can hide a weak chirp. It sets the input offset directly and does not model the boards’ ground connections.

## Dual-Core & DMT/OFDM Architecture
- **Core 0**: Single-threaded TinyUSB device exposing **CDC-ACM 0** (`"SPLDSL CLI"`, Cisco IOS-like serial console) and `GPIO15` status LED.
- **Core 1** (launched via `multicore_launch_core1_with_stack()` with a 24 KB static stack): Real-time Q15 fixed-point TDD-DMT/OFDM modem, DMA-overlapped streaming 32 MHz PIO1 differential Sigma-Delta TX, 500 kS/s round-robin (250 kS/s/wire) differential ADC DMA RX (`48 MHz / 96`, 0 ppm) with early silence stop, 64-point real-valued Q15 FFT/IFFT (via 32-point complex core in SRAM), 12-sample cyclic prefix (48 µs), 1-tap per-subcarrier equalizer, baseband sampling-clock-offset pilot tracking, 15-bit PRBS scrambler, adaptive K=5 soft Viterbi FEC (Rate-1/2 on handshake/low-SNR, Rate-2/3 on mid-SNR, Rate-3/4 on high-SNR, Rate-5/6 supported), up to 1024-byte MAC frames, and CRC-16-CCITT.
- **Lock-free SPSC ring buffers (`__dmb()`)** bridge Core 0 ↔ Core 1.
- **SPLDSL Handshake & Master-Selected PHYs**: `Offline (Idle) → Dialing → Training (low-frequency BPSK + Rate-1/2 channel sounding, per-tone SNR measurement, Master-authoritative line profile & per-tone bit-loading: off / BPSK / QPSK / 16-QAM / 64-QAM across 26 data tones up to 513 kbps raw) → Showtime`, returning cleanly to `Offline` when the wire is unplugged. There is **no automatic PHY picking or fallback**: the default PHY is **DMT**, and the **Master** can explicitly select **Chirp Spread Spectrum (`CSS-SF4`)** (for extreme low-SNR / high-RC lines, `7.8 kbps` raw) via `dsl phy <dmt|css>`. The Slave automatically detects and locks onto whichever PHY the Master dials with.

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

Press **Enter** to open user EXEC (`>`). Use `enable` for privileged EXEC (`#`), `disable` to return, and `exit` or `logout` to close the session. Anyone with local USB access can enter privileged EXEC without a password. Disconnecting resets privileges, session history, paging and pending prompts.

A typical session on the Master looks like this. The Slave uses the same commands with its own hostname.

```text
SPLDSL-RP2350-A>enable
SPLDSL-RP2350-A#term len 0
SPLDSL-RP2350-A#sh int br
SPLDSL-RP2350-A#conf t
Enter configuration commands, one per line.  End with CNTL/Z.
SPLDSL-RP2350-A(config)#int d0
SPLDSL-RP2350-A(config-if)#do sh run int d0
SPLDSL-RP2350-A(config-if)#end
SPLDSL-RP2350-A#sh run | include ^interface
SPLDSL-RP2350-A#test dsl ping 4
```

- **Editing and help**. Use `sh?` for matching keywords, `show ?` for continuations, Tab for completion and arrows or Ctrl-P/N for history. Inspect the session with `show history`, `show terminal` and `show privilege`. Use `exit` to go up one configuration level, or `end` / Ctrl-Z to return to privileged EXEC. Paste the configuration body from the first `!` through `end` under `configure terminal`.
- **Display**. The default length is 24 lines. At `--More--`, Space advances a page, Enter advances one line and `q` quits. Use `terminal length 0` for automation. A single `show` pipe supports `include`, `exclude` and `begin` with case-sensitive literal text and optional `^` and `$` anchors. Full IOS regular expressions are outside this subset. Use `terminal [no] monitor` for asynchronous notifications.
- **Diagnostics**. Try `show interfaces [DSL0] [brief|counters]`, `show dsl tones [brief]`, `show dsl scope [16|32|64]`, `show dsl spectrum [brief]`, `show bandwidth`, `show messages [brief]`, `show logging [brief|csv]` and `show version [brief]`. Use `clear counters` to reset relative counters after confirmation. `clear logging` asks before clearing the log buffer. `clear dsl` retrains the link.
- **SPLDSL extensions**. `test dsl ping [1-20]` checks ARQ acknowledgements from the opposite modem. The default is five probes. `send <text>` sends up to 64 bytes to the peer.
- **Configuration**. Inspect `show running-config [brief]`, `show running-config interface DSL0` and `show startup-config [brief]`. `copy running-config startup-config` asks for the destination filename. Enter accepts the default. `reload` offers to save modified settings before confirmation. `erase startup-config` requires confirmation. Ctrl-C cancels a dialog.
  - **Flash persistence**: `write memory` saves `running-config` (hostname and DSL profile) to the last 4 KB flash sector (CRC-32 verified and loaded automatically at boot); `show startup-config` inspects it and `erase startup-config` clears it.
  - **Diagnostic `test` suite**: `test bandwidth [start|stop]` (12 s bidirectional wire bandwidth test), `test line` (differential copper-line electrical/SNR qualification check), `test retrain` (timed DMT channel-sounding retrain verification), and `test tones` (per-tone SNR margin & active-carrier check).
  - **Dialing (OTE Ring)**: On the Slave in Showtime, `dial` sends an ARQ ring over the copper line to ring the Master's `GPIO14` piezo with the Greek OTE ring cadence.
  - **SPLDSL live `monitor`**: `monitor [interface|tones|scope|spectrum|counters]` opens a live-refreshing ANSI monitor updated on every telemetry tick, with interactive hotkeys (`1`–`5` switch views, `r` retrain, `c` clear counters, `q`/`Esc`/`Ctrl-C` exit).
  - **Live `interface dsl 0` line configuration**: `shutdown` / `no shutdown`, `dsl role <master|slave>`, `dsl sra` / `no dsl sra`, `dsl tdd-timeout <50-500>`, `dsl stats-interval <100-2000>`, `default`, and Master-authoritative line profile settings (`dsl phy <dmt|css>` — default `dmt`, no auto-picking; `dsl target-snr-margin <0-12>`, `dsl max-modulation <bpsk|qpsk|16qam|64qam>`, `dsl tone <2-29|all>` / `no dsl tone <2-29>`, `dsl tone-range <first> <last>` — rejected on Slave so only real effective settings are accepted).

### Reading the line measurements

Line attenuation compares the received power shared by both preamble copies with the nominal transmitted tone power. It includes the transmitter, filter, wire and receiver. Estimated line length is derived from excess attenuation above the ~5.1 dB bench front-end baseline assuming ~6.5 dB/km for 0.5 mm (24 AWG) twisted pair near 60 kHz (shown in `show interfaces`, `monitor interface`, and `test line`). Preamble noise estimates in-band RMS disagreement between the copies, including switching ripple and timing effects. The quiet floor uses the least variable 16-sample window in a capture. RX error rate counts rejected captures, including sync failures, and excludes missed triggers.

The original 214-byte telemetry packet is still readable. New firmware appends 16 bytes for attenuation, preamble noise and TX and demodulation times. The desktop diagnostic `build/sim/pdm_sweep` runs the firmware pulse generator through a one-pole 10 kΩ RC model, then sweeps ADC sampling phase and clock offset without adding cable noise. Capacitance is the total at the shared node. This model omits ADC aperture and nonlinearity, GPIO jitter and supply noise.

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

## Firmware versions

The root [VERSION](VERSION) file sets the release number for the native build and both Pico images. Use `MAJOR.MINOR.PATCH` with decimal components and no leading zeros. Bump the patch for fixes, the minor for compatible features, and the major for breaking changes. Reset lower components to zero when bumping a higher one.

The USB banner, `show version` and `show version brief` display the build version. Git builds append `+g<commit>` and add `-dirty` when tracked files have local changes. Builds without Git metadata use the release number alone. Compare both boards’ build versions when troubleshooting the link.

To release, update `VERSION`, commit the change, tag the commit as `vMAJOR.MINOR.PATCH` and build both boards from the same clean checkout. Use `picotool info spldsl_pico.uf2` to check the release number in each image. The flash configuration and telemetry formats have independent versions.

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

## License

SPLDSL is open-source software licensed under the [GNU General Public License, version 3 only](LICENSE) (`GPL-3.0-only`).
