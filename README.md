# SPLDSL (Splat-DSL) Copper Wireline Modem

The goal is [ITU-T G.992.2 Annex A](https://www.itu.int/ITU-T/recommendations/rec.aspx?lang=en&rec=4719) full-duplex DMT over twisted-pair copper on two Pico 2 W (RP2350) boards, while keeping the G.994.1 (A43) handshake and G.992.2 initialization/Showtime path standards-compliant enough for a commercial ADSL router (such as a TP-Link TD-W8961N) to sync to the Master (ATU-C), alongside SPLDSL's custom TDD-DMT and CSS operating modes.

**Live Pico-to-Pico Showtime verified.** Both RP2350 boards sync reliably into full-duplex ITU-T G.992.2 Showtime with ATM cell delineation, bidirectional `test dsl ping`, ARQ text messaging, and 12 s full-duplex wire bandwidth tests (`~27.8 kbps` downstream / `~55.6 kbps` upstream goodput, zero TX DMA stalls, zero RX ring slips) using a two-stage **330 Ω / 470 pF** passive RC low-pass filter on `GPIO20/21` with `GPIO26 (ADC0)` tapped at **`Line+`** (and `GPIO27` at `Line-`). Commercial router interoperability remains to be bench-verified against physical router hardware.

## Signal path

- **Analog front end (both boards)**: `GPIO20 (TX+) → 330 Ω → X+ (470 pF to GND) → 330 Ω → Line+ (470 pF to GND, GPIO26 / ADC0 tapped here)` and symmetrically `GPIO21 (TX-) → 330 Ω → X- (470 pF to GND) → 330 Ω → Line- (470 pF to GND)`. Tapping `ADC0` at `Line+` (after both RC poles) suppresses the 35.328 MHz PDM carrier and delivers ~21 dB upstream SNR (Master) and ~13 dB downstream SNR (Slave) over twisted-pair copper.
- The [G.994.1 A43 handshake](https://www.itu.int/rec/dologin_pub.asp?id=T-REC-G.994.1-199907-S%21%21PDF-E&lang=e&type=items) uses differential phase modulation at 539.0625 symbols/s. Upstream carriers are 9, 17 and 25. Downstream carriers are 40, 56 and 64. Each symbol spans eight DMA blocks. The ADC target of 444.1875 kHz places the three downstream signals in distinct bins after sampling.
- During DMT, both ADCs target 414 kHz. Each block contains 96 samples plus a six-sample cyclic prefix. The receiver cancels local TX echo with an 8-tap time-domain NLMS filter driven by a crystal-locked hardware TX reference, locates the repeated REVERB waveform, and tracks crystal clock drift through MEDLEY and Showtime.
- Both Picos run at an exact **138.000 MHz** system clock (0 ppm relative to 1.104 MHz) and 48 MHz USB/ADC clock. The central unit synthesizes 272 samples per DMT symbol at 1.104 MHz; the remote synthesizes 68 samples at 276 kHz. PIO1 emits complementary 1-bit sigma-delta PDM at **35.328 MHz** (`138 MHz / 3.90625`) from endless hardware-wrapped DMA rings.
- When the G.994.1 non-standard capability field identifies another SPLDSL Pico, the 414 kHz narrow-band profile limits upstream tones to 7–17 and downstream tones to 37–47 (strictly gated on SPLDSL peer detection so a standards-compliant router gets full-band G.992.2 Annex A). The full-rate remote receiver model remains covered in native tests.
- At initialization the Pico pair precomputes periodic MEDLEY waveforms (511 symbols on ATU-C, 63 symbols on ATU-R) and pre-initializes all FFT/IFFT/QAM SRAM lookup tables at boot. Both retain a dedicated 24 KiB Core 1 stack.
- A zero-byte allocation in either direction forces retraining. The USB link state requires ATM synchronization. After 60 consecutive superframes without ATM synchronization the receiver restarts the handshake.

## Verification

Run the native suite below. `test_g992_2` checks A43 timing, FFT output, ATM synchronization, exact bidirectional payloads and acknowledgements. The 414 kHz cases include 75% local echo, added noise, delayed arrivals and a 30 ppm relative clock offset. It also regression-tests the host-facing services end to end over a simulated full-duplex wire: 64-byte CLI messages fragmented across two ATM cells, ARQ retransmission of a message in flight across a retrain, bounded retries with a `TextFail` report when the peer's ACK path is saturated, duplicate/out-of-order cell deduplication, the full-duplex bandwidth test (both consoles report `Complete` with nonzero bytes in both directions, and `stop` propagates to the peer), and automatic retrain on line-profile changes. `test_serial_console` covers the CLI surface: ping over the dedicated echo path, `TextFail` handling, the 64-byte send limit, the retrain notice on profile changes and the relabeled counters. These are simulated channels. On the bench, check both consoles for nonzero reciprocal rates and verify bidirectional probes and received messages before claiming a live link.

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Configuration and diagnostics on this branch

The CLI keeps the Cisco-like surface but only offers what the G.992.2 transceiver actually applies, because accepting a command and discarding it would report success for a no-op. Under `interface dsl 0` these are the accepted settings:

- `shutdown` / `no shutdown` — takes the transceiver Offline (TX High-Z) and back to the G.994.1 handshake.
- `dsl target-snr-margin <0-12>` — target margin used by per-tone bit loading. G.992.2 only applies the margin and bits-per-tone cap during initialization (MSG1 / RATES / B&G), so a change triggers an automatic retrain; the console announces it (`%DSL-5-PROFILE`) and the line returns to Showtime on its own.
- `dsl max-modulation <qpsk|16qam|64qam>` — per-tone bits cap. G.992.2 loads a minimum of 2 bits/tone, so `bpsk` is not offered. Same automatic-retrain behavior as the margin.
- `dsl stats-interval <100-2000>` — telemetry publish interval; applied without a retrain.

The legacy TDD-DMT commands `dsl phy`, `dsl role`, `dsl sra`, `dsl tone`, `dsl tone-range` and `dsl tdd-timeout` are not in the grammar and are rejected with the `^` marker. The transceiver is full-duplex with a training-negotiated band, the node role is fixed per board by `SPLDSL_NODE_ROLE`, and there is no rate adaptation or tone masking. `show running-config` therefore prints only the settings above, so pasting the configuration body back under `configure terminal` is accepted.

The target margin and modulation cap are **per board**. MSG1 advertises both, but the receiver does not apply the remote value, so set them on each board when you want a symmetric profile. A configuration saved by the older TDD-DMT firmware is normalized on load: PHY, SRA, tone mask and TDD slot are reset, and a stored BPSK cap is raised to the G.992.2 minimum.

Diagnostics report the negotiated G.992.2 band rather than the legacy 250 kHz plan:

- `show dsl tones [brief]` and `show dsl spectrum [brief]` label the active receive band by its real tone numbers and frequencies (4312.5 Hz spacing), mark the band pilot, and print the negotiated payload rate. Before training completes they say the band is not negotiated yet.
- `show dsl scope` plots the echo-cancelled RX capture as a normalized waveform with relative full-scale rows; the firmware does not calibrate it to volts, so no voltage axis is claimed.
- `test tones` reports the same band plus per-tone SNR extremes.
- `test line` and `show interfaces` report link state, SNR, estimated attenuation and length, the MEDLEY clock-drift estimate, RX error rate and the DMA/ADC counters. `clock drift` reads `not yet estimated` until MEDLEY produces one.
- `show interfaces dsl 0 counters` reports superframe counts, CRC/RS/HEC errors, RS-corrected bytes, ADC overruns, TX DMA stalls, RX ring slips, the last and worst-case per-symbol processing time against the 246 µs DMT symbol budget, and the ATM/G.994.1 diagnostic slots for the current phase. `test line` additionally checks RX ring slips and the worst-case symbol time.
- Signal peak-to-peak, DC bias, edge rise time, preamble noise and the quiet floor are **not measured** by this firmware and are listed as not measured instead of being printed as readings.

## User-plane services on the private ATM PVC

CLI text, echo probes and the bandwidth test ride the user-plane ATM PVC (VPI=0, VCI=35) inside the 48-byte cell payloads:

- **`send <text>` (1–64 bytes)** — messages up to 64 bytes are fragmented across two ATM text cells (42 payload bytes per cell) and reassembled on the peer; longer input is rejected by the CLI grammar. Delivery is reliable with **bounded retransmissions**: the sender keeps one message in flight, retransmits every 150 ms up to four times when the peer's ACK is missing, then reports the message as failed (`%ARQ-5-FAIL`) instead of retrying forever. The receiver delivers each message once, drops duplicate/out-of-order cells and re-ACKs duplicates so a lost ACK cannot stall the sender. A message in flight when the wire drops is requeued and retransmitted after the retrain; because the peer's reassembly state also restarts, delivery is **at-least-once** across retrains (a message may appear twice if its ACK was lost). 65-byte input is rejected before any side effect.
- **`test dsl ping [1-20]`** — uses the transceiver's dedicated G.992.2 echo path (ATM `PingReq`/`PingReply` cells), not ARQ text. The peer's transceiver answers directly, so probes never appear as chat messages on the peer and never consume message sequence numbers. The console matches replies by ping id and ignores stale ids.
- **`test bandwidth [start|stop]`** — a 12-second full-duplex wire test: both directions run for the whole duration. The initiator sends a `SpeedCtl(start)` cell so the peer runs its side; both modems report progress and a terminal `Complete`/`NoAcks`/`Stopped`/`LinkLost` status to their consoles (`show bandwidth`, `%SPEEDTEST-6-DONE`). A terminal report is re-sent a bounded number of times so a dropped inter-core packet cannot leave the console stuck on "Testing wire". `stop` (or Ctrl-C) propagates to the peer. TX goodput counts bytes this node put on the wire; RX goodput counts bytes this node received.
- **SPLDSL extensions (not ITU-T)** — `dial` (Slave only) sends an ARQ `/dial` message that rings the Master's piezo buzzer with the Greek OTE 425 Hz cadence, and the Master plays ETSI/OTE handshake audio during Dialing/Training. These are SPLDSL bench conveniences; G.992.2/G.994.1 defines no such user-plane ring or audio.

## Core 1 real-time budget

The G.992.2 DMT symbol period is 246.377 µs (102 samples at 414 kHz, or 68 at 276 kHz — both profiles). Core 1 paces one block exchange per symbol: `exchange_block` tops up the hardware TX ring and busy-waits for 102 new ADC samples, then `step_dmt_symbol` runs the RX FFT/FEQ/QAM demap, RS decode, CRC-8 and ATM delineation plus the TX encode/IFFT. The heaviest single-symbol work (256-pt FFT, RS decode, tone mapping) is tens of microseconds on the RP2350 at 110.4 MHz, comfortably inside the budget; the 250 ms telemetry publish is a one-shot spike of similar size. If a symbol ever overruns, the 256-sample RX ring (≈2.5 symbols of slack) resyncs and discards the backlog, which corrupts the affected cells and triggers a retrain. Two counters make this observable: **RX ring slips** counts those resyncs and **worst-case symbol time** is the boot high-water mark of per-symbol processing. Both are shown in `show interfaces dsl 0 counters`, and `test line` grades the worst-case time against the 246 µs budget (PASS ≤ 246 µs, WARN ≤ 492 µs, FAIL above). ADC FIFO overruns and TX DMA stalls remain visible as before.

## Region

The build targets G.992.2 **Annex A** with the G.994.1 A43 handshake, which is the correct variant for Greek/EU POTS lines: the downstream band is tones 32–127 (138.0–547.7 kHz) and the upstream band starts at tone 7 (30.1875 kHz), above the voice band, so no splitter is required. There is no region or annex switch in the firmware; Annex A is compiled in. Note that both Pico endpoints run the experimental narrow-band 414 kHz profile (upstream tones 7–17, downstream 37–47), which is a subset of Annex A shared only between two SPLDSL units and will not interoperate with an OTE DSLAM.

---

# Legacy TDD-DMT / CSS reference

The following TDD modem description and measurements apply to the SPLDSL TDD-DMT / CSS implementation. The board wiring, native build and firmware build instructions remain useful.

SPLDSL is a custom dual-core **TDD-DMT / OFDM** wireline modem (`core/libspldsl`) for **Raspberry Pi Pico 2 W (RP2350, Master, `SPLDSL-RP2350-A`)** and **Pico 2 W (RP2350, Slave, `SPLDSL-RP2350-B`)** (`firmware/pico-sdk/`), with a **Cisco IOS-like USB serial CLI** and desktop channel simulator and unit tests (`sim/`).

## Hardware Wiring (Both Boards — Differential TDD)
- **Power Decoupling**: `100 nF` (`104`) ceramic capacitor between `3V3` and `GND` close to each Pico.
- **TX+ / TX− (2-stage passive RC filter, ADC at mid node)**:
  - `GPIO20` (Pin 26, `TX+`) → `10 kΩ` → mid node `X+` (`22 pF` → `GND`, `GPIO26 / ADC0` connected here) → `10 kΩ` → local **`Line+`** node (`22 pF` → `GND`)
  - `GPIO21` (Pin 27, `TX-`) → `10 kΩ` → mid node `X-` (`22 pF` → `GND`, `GPIO27 / ADC1` connected here) → `10 kΩ` → local **`Line-`** node (`22 pF` → `GND`)
  - Driven in exact lockstep by a 32.000 MHz DMA-fed **PIO1 complementary 1-bit Sigma-Delta DAC** (`out pins, 2`, `128 MHz / 4` exact integer divider on both boards for zero fractional edge jitter; 2nd-order noise shaping runs at 1 MHz = 4× baseband sample rate feeding 32-bit PDM LUT words = 128 bits/sample); both TX pins switch to **High-Z** during RX, so the incoming signal also passes through the local `10 kΩ / 22 pF` RX anti-alias stage.
- **RX+ / RX−**:
  - `GPIO26` (Pin 31, `ADC0`) connected to the local **`X+`** mid node.
  - `GPIO27` (Pin 32, `ADC1`) connected to the local **`X-`** mid node.
  - Sampled in hardware round-robin ADC DMA at **500.000 kS/s** (`48 MHz / 96`, 250.000 kS/s per wire, 0 ppm) and combined differentially (`2048 + (ADC0 - ADC1) / 2`) with early silence stop.
- **Twisted pair**: Connect Pico A `Line+` to Pico B `Line+` and Pico A `Line−` to Pico B `Line−`. Hardware testing confirmed operation over the pair without a shared ground. For bench testing, try 30 cm twisted leads with optional matched inline series resistors to simulate cable loss.
- **Status LED (`GPIO15`, Pin 20)**: shows the live link state most of the time and interrupts it with the code of the last failure. The modem keeps retrying underneath, so displaying a code never delays a sync attempt.
  - Live patterns:
    - **Offline** (`Idle`, powered, no link): one short flash every 2 s
    - **Dialing** (handshake): even blink, 1 Hz
    - **Training**, or Showtime younger than 2 s: fast blink, 5 Hz
    - **Stable Showtime** (held ≥ 2 s): solid on, with brief dips for data
  - Failure code: dark 1 s, then slow flashes, then dark 1 s again. The code repeats after ~5 s of live status and clears once Showtime has held for 2 s; a new failure replaces the old code.
    - 1 flash: the handshake started and gave up
    - 2 flashes: training failed
    - 3 flashes: reached Showtime but dropped within 2 s
    - 4 flashes: a stable link was lost later
  - A board that has never heard a peer does not report a handshake failure — it only heartbeats. Deliberate local resets (`clear dsl`, `shutdown`, config changes) are not failures either.
- **Passive Piezo Buzzer (`GPIO14`, Pin 19, Master board)**:
  - Driven as a 50% duty-cycle PWM square wave (slice 7A, 1 MHz tick) on Core 0 — a square wave is louder on the passive piezo than a shaped sine. Automatically plays real DSL handshake audio during `Dialing` (ETSI/OTE 425 Hz) and `Training` (V.25 2100 Hz + DMT training warble), then goes silent in `Showtime`/`Idle` (and replays automatically on any retrain). When phoned by the Slave via `dial`, rings with the Greek OTE 425 Hz cadence (`1.0 s ON / 4.0 s OFF`).

### How the two-wire link works

The transmitter drives opposite levels on GPIO20 and GPIO21 for every PDM bit. The two wires carry the differential signal and its return. At the receiver, the matched 22 pF capacitors on opposite legs provide an AC path through the receiver’s local ground node. This path does not require a ground wire between boards.

During receive, the TX pins switch to high impedance. The wake detector subtracts ADC1 from ADC0. During burst reception, the firmware also compensates for the 2 µs sampling offset before subtraction. A steady voltage offset common to both inputs cancels as long as neither ADC clips.

If wake detection fails, check both raw ADC readings during the peer’s chirp for clipping near 0 or 4095. The native `test_common_mode_wake` models how clipping can hide a weak chirp. It sets the input offset directly and does not model the boards’ ground connections.

## Dual-Core & DMT/OFDM Architecture
- **Core 0**: Single-threaded TinyUSB device exposing **CDC-ACM 0** (`"SPLDSL CLI"`, Cisco IOS-like serial console) and `GPIO15` status LED.
- **Core 1** (launched via `multicore_launch_core1_with_stack()` with a 24 KB static stack): Real-time floating-point TDD-DMT/OFDM modem, DMA-overlapped streaming 32 MHz PIO1 differential Sigma-Delta TX, 500 kS/s round-robin (250 kS/s/wire) differential ADC DMA RX (`48 MHz / 96`, 0 ppm) with early silence stop, 64-point real-valued floating-point FFT/IFFT (via 32-point complex core in SRAM), 12-sample cyclic prefix (48 µs), 1-tap per-subcarrier equalizer, baseband sampling-clock-offset pilot tracking, 15-bit PRBS scrambler, adaptive K=5 soft Viterbi FEC (Rate-1/2 on handshake/low-SNR, Rate-2/3 on mid-SNR, Rate-3/4 on high-SNR, Rate-5/6 supported), up to 1024-byte MAC frames, and CRC-16-CCITT.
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

From the repository root, run the native C++ test suites (`test_phy_tiers`, `test_e2e_modem`, `test_mac`, `test_status_led`, `test_sigma_delta`, `test_serial_console`):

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
cmake -B build-master -DPICO_BOARD=pico2_w -DSPLDSL_NODE_ROLE=MASTER
cmake --build build-master -j
# Copy build-master/spldsl_pico.uf2 to the RP2350 drive
```

### Node B — Pico 2 W (RP2350, Slave, `SPLDSL-RP2350-B`)
```bash
cd firmware/pico-sdk
cmake -B build-slave -DPICO_BOARD=pico2_w -DSPLDSL_NODE_ROLE=SLAVE
cmake --build build-slave -j
# Copy build-slave/spldsl_pico.uf2 to the RP2350 drive
```

## License

SPLDSL is open-source software licensed under the [GNU General Public License, version 3 only](LICENSE) (`GPL-3.0-only`).
