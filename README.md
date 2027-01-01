# SPLDSL (Splat-DSL) Copper Wireline Modem

The goal is [ITU-T G.992.2 Annex A](https://www.itu.int/ITU-T/recommendations/rec.aspx?lang=en&rec=4719) full-duplex DMT over twisted-pair copper on two Pico 2 W (RP2350) boards, while keeping the G.994.1 (A43) handshake and G.992.2 initialization/Showtime path standards-compliant enough for a commercial ADSL router (such as a TP-Link TD-W8961N) to sync to the Master (ATU-C), alongside SPLDSL's custom TDD-DMT and CSS operating modes.

**Live Pico-to-Pico and commercial ADSL router Showtime verified.** Both RP2350 boards run all three operating modes live from the CLI without reboot (`glite`, `spldsl`, `css`, plus `auto` on Slave). In full-duplex ITU-T G.992.2 (G.lite) mode over twisted-pair copper using the two-stage **330 Ω / 470 pF** passive RC low-pass filter on **HSTX `GPIO12/13`** (Pin 16 / Pin 17) with `GPIO26 (ADC0)` tapped at **`Line+`** (and `GPIO27` initialized High-Z at `Line-`), Pico-to-Pico links maintain uninterrupted Showtime with ATM cell delineation (`SYNC`, zero HEC errors, zero RX ring slips), bidirectional `test dsl ping`, ARQ text messaging, and 12 s full-duplex wire bandwidth tests (~27.4 kbps DS / ~110.7 kbps US sustained ATM goodput at 32 / 128 kbps line rates), and the Master (ATU-C) also supports ITU-T G.994.1 + G.992.2 Annex A Showtime with a commercial Broadcom-based TP-Link TD-W8961N router (AC-coupled via 100 nF series capacitors on `Line+`/`Line-`).

## Signal path

- **Analog front end (both boards)**: `GPIO12 (Pin 16, HSTX TX+) → 330 Ω → X+ (470 pF to AGND) → 330 Ω → Line+ (470 pF to AGND, GPIO26 / ADC0 tapped here)` and symmetrically `GPIO13 (Pin 17, HSTX TX-) → 330 Ω → X- (470 pF to AGND) → 330 Ω → Line- (470 pF to AGND, GPIO27 / ADC1 initialized High-Z via adc_gpio_init)`. Tapping `ADC0` at `Line+` (after both RC poles) suppresses the 62.100 MHz DDR HSTX PDM carrier and delivers **~24.4 dB upstream SNR** (Master, 19/19 tones up to 16-QAM) and **~19.4 dB downstream SNR** (Slave, 15/15 tones up to 8-QAM) over twisted-pair copper.
  - **Analog ground & reference wiring**: Return the RC filter capacitors to **`AGND` (Pin 33)** rather than noisy digital GND pins, and optionally decouple **`ADC_VREF` (Pin 35)** (or supply an external quiet reference / pull `GPIO23` SMPS PFM/PWM mode appropriately on custom layouts) to minimize RP2350 ADC noise. When AC-coupling `Line+`/`Line-` via 100 nF series capacitors for commercial router interop, add external Schottky clamping diodes (e.g. BAT54S to `3V3`/`AGND`) on `Line+`/`Line-` for ESD/transient protection, and note that pure TDD RX requires high-impedance mid-rail bias (e.g. 100 kΩ to `3V3` and 100 kΩ to `AGND`) if permanently AC-coupled so floating inputs stay centered inside the ADC window.
- **RP2350 HSTX differential DAC & exact integer clock lock**: Both G.lite FDD (`PicoFddHal`) and SPLDSL/CSS TDD (`PicoLineHal`) use the RP2350 **HSTX** peripheral on `GPIO12 (TX+)` and `GPIO13 (TX-)` with hardware complementary inversion (`HSTX_CTRL_BIT1_INV`), `12 mA` fast-slew output drive, digital input buffers disabled (`IE=0`) during TX, true High-Z (`GPIO_FUNC_NULL`, pulls off, `IE=0`) when offline or receiving, and high-priority DMA on both TX and RX channels.
- **Live multi-mode engine & clock switching**: Core 1 hosts either the G.992.2 FDD engine (`124.200 MHz` exact `pll_sys` via `REFDIV=2, FBDIV=207, POSTDIV=5×2`) or the SPLDSL/CSS TDD engine (`128.000 MHz` exact `pll_sys`, `32.000 MHz` SDR HSTX PDM via `128 MHz / 4`) in mutually-exclusive static storage, cleanly tearing down DMA/HSTX/ADC, parking `clk_adc`/`clk_hstx` on `48 MHz pll_usb`, and coordinating a lock-free `clk_sys` switch with Core 0 whenever `dsl operating-mode` changes — no reboot required. Both modes drive the `GPIO15` status LED and `GPIO14` piezo audio.
- The [G.994.1 A43 handshake](https://www.itu.int/rec/dologin_pub.asp?id=T-REC-G.994.1-199907-S%21%21PDF-E&lang=e&type=items) uses differential phase modulation at 539.0625 symbols/s. Upstream carriers are 9, 17 and 25. Downstream carriers are 40, 56 and 64. Each symbol spans eight DMA blocks. During G.994.1, `clk_adc` runs from `48 MHz pll_usb` at 444.1875 kHz nominal so the three downstream carriers land in distinct bins.
- During G.992.2 DMT, both `clk_adc` and `clk_hstx` lock directly to the **`124.200 MHz` `pll_sys`** domain with **0.000 ppm relative drift and zero fractional Bresenham clock jitter**:
  - **`clk_adc = pll_sys / 3 = 41.400 MHz`**, `adc_set_clkdiv(99.0f)` (100 cycles) → **exact `414.000 kHz`** (96 samples + 6-sample cyclic prefix = 102 samples per 246.377 µs symbol).
  - **`clk_hstx = pll_sys / 4 = 31.050 MHz`** (even integer divider = exact 50.0% duty cycle) → **exact `62.100 MHz` DDR** complementary 1-bit sigma-delta PDM (30 bits/word = `2.070 MHz` word rate = exact `5×` the `414.000 kHz` ADC rate; 510 words/DMT symbol, 15 words per 8 ATU-C samples @ `1.104 MHz` or per 4 ATU-R samples @ `552 kHz`) from endless hardware-wrapped DMA rings. The remote (ATU-R) synthesizes 136 samples per symbol at **552 kHz** (128-pt IFFT + 8-sample CP) to eliminate the 276 kHz spectral image that would otherwise alias onto Slave's 414 kHz downstream receive band.
- When the G.994.1 non-standard capability field identifies another SPLDSL Pico, the 414 kHz narrow-band profile uses **upstream tones T7–T25** (19 tones, 30.2–107.8 kHz) and **downstream tones T33–T47** (15 tones, 142.3–202.7 kHz, plus pilot T64), with ITU-T G.992.2 Section 11.4.4 dynamic `C-RATES-RA` rate adaptation. This narrowband profile is strictly gated on G.994.1 SPLDSL peer negotiation so a standards-compliant commercial ADSL router talking to the Master receives full-band G.992.2 Annex A behavior. The full-rate remote receiver model remains covered in native tests.
- All G.992.2 hot-path DSP (hand-written ARMv8-M `ldmia`+`smlad` 96-pt FFT and narrowband IFFT kernels, inlined QAM slicers, O(1) single-error Reed-Solomon fast path, and confidence-gated / magnitude-clamped Showtime FEQ tracking) runs from SRAM on Core 1 with a dedicated 24 KiB stack and zero Showtime slips/stalls.
- A zero-byte allocation in either direction forces retraining. The USB link state requires ATM synchronization. After 60 consecutive superframes without ATM synchronization the receiver restarts the handshake.

## Verification

Run the native suite below. `test_g992_2` checks A43 timing, FFT output, ATM synchronization, exact bidirectional payloads and acknowledgements. The 414 kHz cases include 75% local echo, added noise, delayed arrivals and a 30 ppm relative clock offset. It also regression-tests the host-facing services end to end over a simulated full-duplex wire: 64-byte CLI messages fragmented across two ATM cells, ARQ retransmission of a message in flight across a retrain, bounded retries with a `TextFail` report when the peer's ACK path is saturated, duplicate/out-of-order cell deduplication, the full-duplex bandwidth test (both consoles report `Complete` with nonzero bytes in both directions, and `stop` propagates to the peer), and automatic retrain on line-profile changes. `test_serial_console` covers the CLI surface: ping over the dedicated echo path, `TextFail` handling, the 64-byte send limit, the retrain notice on profile changes and the relabeled counters. These are simulated channels. On the bench, check both consoles for nonzero reciprocal rates and verify bidirectional probes and received messages before claiming a live link.

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Configuration and diagnostics (Multi-Mode CLI)

The CLI follows Cisco IOS / IOS XE conventions and only accepts settings that apply to the currently configured operating mode and board role. Under `interface dsl 0`:

- `dsl operating-mode {glite | spldsl | css}` (Master, default `glite`; `auto` is rejected on Master) / `dsl operating-mode {auto | glite | spldsl | css}` (Slave, default `auto`) — switches live between ITU-T G.992.2 (G.lite), SPLDSL TDD-DMT, and SPLDSL CSS-SF4 without rebooting. In `auto` mode the Slave cycles between G.lite and SPLDSL/CSS every 4.5 s while idle and locks onto whichever mode the Master transmits. `no dsl operating-mode` restores the role default.
- `shutdown` / `no shutdown` — takes the active transceiver Offline (TX High-Z) and back into handshake/dialing.
- `dsl target-snr-margin <0-12>` — target margin used by per-tone bit loading. In G.lite mode this applies per board and triggers an automatic retrain (`%DSL-5-PROFILE`); in SPLDSL TDD-DMT mode it is Master-authoritative.
- `dsl max-modulation <qpsk|16qam|64qam>` (plus `bpsk` in `spldsl`/`css` mode) — per-tone bits cap. G.992.2 loads a minimum of 2 bits/tone, so `bpsk` is rejected in `glite` mode.
- `dsl stats-interval <100-2000>` — telemetry publish interval; applied without a retrain.
- SPLDSL TDD-DMT mode (`dsl operating-mode spldsl`) additionally enables `dsl sra` / `no dsl sra`, `dsl tone <2-29|all>` / `no dsl tone <2-29>`, `dsl tone-range <first> <last>`, and `dsl tdd-timeout <50-500>`. These commands are rejected in `glite` mode so no-op settings are never accepted. Legacy `dsl phy` and `dsl role` are rejected (board role is fixed at build time by `SPLDSL_NODE_ROLE`). `show running-config` emits only valid replayable commands for the active operating mode, and flash persistence (`PersistedConfig` v8, with automatic v7 migration) preserves `operating_mode`, Wi-Fi uplink settings, ATM PVC / PPPoE settings, IPv6 mode/prefix settings, and local PPPoE subscriber accounts.

## Master DSLAM Networking (Wi-Fi Uplink, ATM/AAL5, PPPoE BRAS & Dual-Stack IPv4/IPv6)

On the **Master** (`SPLDSL_NODE_ROLE=MASTER`) RP2350, Core 1 passes raw non-idle 53-byte ATM cells across lock-free 64-cell SPSC rings to Core 0, where the DSLAM upper-layer stack (`core/include/spldsl/dslam_net.hpp`, `firmware/pico-sdk/src/wifi_uplink.cpp`) provides real dual-stack IPv4/IPv6 connectivity for our Slave CPE or a commercial ADSL router (such as the TP-Link TD-W8961N) using the Pico 2 W's CYW43439 Wi-Fi radio (`pico_cyw43_arch_lwip_poll`) as the WAN uplink:

- **ATM / AAL5 SAR & RFC 2684**: Demuxes the configured PVC (default Greek OTE **VPI 8 / VCI 35**, configurable via `pvc <vpi>/<vci>`) with ITU-T I.363.5 AAL5 CPCS-PDU segmentation/reassembly and big-endian IEEE CRC-32 verification, auto-detecting RFC 2684 Bridged Ethernet **LLC/SNAP** and **VC-MUX** (or forced via `encapsulation <auto|llc-snap|vc-mux>`). Non-idle cells seen on other PVCs are recorded and shown in `show atm pvc`.
- **PPPoE Access Concentrator (RFC 2516) & Dual-Stack PPP (LCP / PAP / CHAP-MD5 / IPCP / IPv6CP)**: Handles PADI/PADO/PADR/PADS/PADT, LCP MRU 1492 + adaptive Echo keepalives, mandatory **PAP** (and **CHAP-MD5** fallback) authentication against local accounts (up to 4 accounts, default `otenet@otenet.gr` / `otenet`, managed via `username <name> password <password>` and `no username <name>`), IPCP IPv4 assignment (default BRAS `100.64.0.1` / peer `100.64.0.2`), and RFC 5072 **IPv6CP** (`0x8057`) in parallel (gracefully handling IPv4-only peers that send LCP `Protocol-Reject`).
- **IPv4 Forwarding & NAPT (Masquerade)**: Translates TCP, UDP, and ICMP Echo flows (128-entry table with TCP MSS clamping, local BRAS ICMP echo replies, TTL=1 ICMP Time Exceeded, and embedded ICMP error translation for `traceroute`) onto the Wi-Fi STA interface via `LWIP_HOOK_IP4_INPUT`.
- **IPv6 Provisioning & Upstream Sharing (`ndp-proxy` / `nat66` / `ula-only`)**: Acquires a global IPv6 address and upstream `/64` prefix + RDNSS on `Wlan0` via lwIP SLAAC, advertises ICMPv6 **Router Advertisements** (MTU 1492 + RDNSS) on PPP, and runs a **DHCPv6-PD server (`IA_PD` + `OPTION_DNS_SERVERS`, RFC 8415)** to delegate a `/64` prefix to the PPPoE client:
  - **`ndp-proxy` (default)**: Delegates the upstream `Wlan0` global `/64` (temporarily falling back to a short-lived ULA `/64` while Wi-Fi is offline), dynamically registers downstream IPv6 hosts' solicited-node multicast MACs (`33:33:ff:xx:yy:zz`) in the CYW43 hardware filter, answers upstream Neighbor Solicitations with Proxy Neighbor Advertisements, and routes global IPv6 packets natively without NAT66.
  - **`nat66`**: Delegates the configured ULA `/64` (default `fd53:504c:4453:1::/64`) and performs stateful NAT66 (64-entry TCP/UDP/ICMPv6 table) onto `Wlan0`'s global IPv6 address (useful on APs that filter non-STA source IPv6 addresses).
  - **`ula-only`**: Delegates the ULA `/64` for local DSL/LAN IPv6 routing without forwarding to `Wlan0`.
- **Master Wi-Fi & DSLAM CLI commands**:
  - `interface wlan 0` → `ssid <1-32 chars>`, `wpa-psk <8-63 chars>` (or `no wpa-psk` for open Wi-Fi), `no shutdown` / `shutdown`, `default`
  - `interface dsl 0` → `pvc <vpi>/<vci>`, `encapsulation <auto|llc-snap|vc-mux>`, `pppoe local-ip <A.B.C.D>`, `pppoe peer-ip <A.B.C.D>`, `ipv6 enable` / `no ipv6 enable`, `ipv6 mode <ndp-proxy|nat66|ula-only>`, `ipv6 prefix <X:X::/64>`
  - Global config → `username <name> password <password>`, `no username <name>`
  - EXEC / diagnostics → `show interfaces [wlan 0] [brief|counters]`, `show ip interface brief`, `show ipv6 interface [brief]`, `show ipv6 neighbors`, `show ipv6 nat translations`, `show atm pvc`, `show pppoe session`, `show ip nat translations`, `ping <A.B.C.D|X:X::X> [repeat <1-20>]` / `ping ipv6 <X:X::X> [repeat <1-20>]` (real ICMPv4/ICMPv6 over Wi-Fi WAN or PPPoE), `clear pppoe session`
  - Save settings with `write memory` so the Master auto-connects to Wi-Fi and serves dual-stack PPPoE automatically on reboot.

## Slave CPE Networking (Dual-Stack PPPoE Client, USB CDC-NCM Ethernet, Wi-Fi SoftAP, DHCPv4/SLAAC & Native IPv6)

On the **Slave** (`SPLDSL_NODE_ROLE=SLAVE`) RP2350, Core 1 passes raw non-idle 53-byte ATM cells across the same lock-free SPSC rings in **all three operating modes** (`glite` G.992.2 ATM TC, `spldsl` TDD-DMT multi-cell `NetData` bursts, and `css` SF4 sub-cell fragmented bursts — also enabled on the Master TDD/CSS path). Core 0 runs the full dual-stack CPE router (`core/include/spldsl/cpe_net.hpp`, `firmware/pico-sdk/src/usb_net.cpp`, `firmware/pico-sdk/src/wifi_ap.cpp`):

- **Dual-Stack PPPoE Client (RFC 2516) & PPP (LCP / PAP / CHAP-MD5 / IPCP / IPv6CP / DHCPv6-PD)**: Automatically dials the configured ATM PVC (default `8/35`, RFC 2684 LLC/SNAP or VC-MUX) once DSL enters Showtime, authenticates with PAP or CHAP-MD5 (default `otenet@otenet.gr` / `otenet`), obtains IPv4 WAN + DNS via IPCP, negotiates **IPv6CP** (`0x8057`), sends ICMPv6 RS, and requests a delegated `/64` LAN prefix + DNSv6 via **DHCPv6-PD (`IA_PD`)**.
- **Unified Dual-Stack LAN Gateway (`Lan0`, default `192.168.42.1/24` + delegated `/64`)**: Bridges two client-facing LAN ports into one plug-and-play dual-stack router subnet with ARP responder, RFC 2131 DHCPv4 server (`.100`–`.115`), transparent IPv4 UDP/53 DNS proxy, IPv4 NAPT, plus **IPv6 SLAAC Router Advertisements** (PIO + MTU 1492 + RDNSS + prefix deprecation on renumbering), **Stateless DHCPv6** (`Information-Request` DNS responder), **NDP neighbor cache & NS/NA responder**, and **native IPv6 routing** (no NAT66 on Slave, with Hop Limit / Packet Too Big / TCP MSS clamping):
  - **`Usb0` (USB CDC-NCM Ethernet, PID `0x000D`)**: Composite USB device exposing both the serial CLI (`SPLDSL CLI`) and a driverless USB Ethernet adapter (`SPLDSL USB Ethernet`) on Linux, macOS, and Windows.
  - **`Wlan0` (CYW43439 Wi-Fi SoftAP)**: Raw-Ethernet AP (`CYW43_LWIP=0`, default SSID `SPLDSL-CPE`, WPA2-PSK `spldsl1234`, SMPS forced-PWM preserved for ADC noise floor).
- **Slave CPE CLI commands**:
  - `interface dsl 0` → `pvc <vpi>/<vci>`, `encapsulation <auto|llc-snap|vc-mux>`, `pppoe username <user> password <pass>` (`no pppoe` restores default), `ipv6 enable` / `no ipv6 enable`
  - `interface wlan 0` → `ssid <1-32 chars>`, `wpa-psk <8-63 chars>` (`no wpa-psk` for open AP), `shutdown` / `no shutdown`, `default`
  - `interface lan 0` → `ip address <A.B.C.D>` (`no ip address` / `default` restores `192.168.42.1`)
  - EXEC / diagnostics → `show interfaces [dsl 0|wlan 0|usb 0|lan 0] [brief|counters]`, `show ip interface brief`, `show ip dhcp binding`, `show ipv6 interface [brief]`, `show ipv6 neighbors`, `show atm pvc`, `show pppoe session`, `show ip nat translations`, `ping <A.B.C.D|X:X::X> [repeat <1-20>]` / `ping ipv6 <X:X::X> [repeat <1-20>]` (routes over PPPoE WAN or local `Lan0`), `clear pppoe session` (sends PADT and redials).

Diagnostics adapt automatically to the active operating mode:

- `show dsl interface [DSL0]` (User and Privileged EXEC) — Cisco IOS-style DSLAM summary showing status, configured & trained operating mode, G.994.1 / G.992.2 init state, band profile, last drop reason, negotiated TX/RX speeds and bits/symbol, loaded tones, RS framing `(K, R)`, SNR / target margin, attenuation & estimated length, far-end `R-MSG` metrics, clock drift, echo canceller pre/post RMS, ATM TC state / cells / HEC errors, CRC-8 / RS corrected / uncorrectable / sync misses, superframes, and real-time symbol processing budget (`demod`, `worst / 246 us`, `hal`, `slips`, `stalls`, `over`).
- `show dsl tones [brief]` and `show dsl spectrum [brief]` label the active receive band by its real tone numbers and frequencies (4312.5 Hz spacing in G.lite, 3906.25 Hz in SPLDSL TDD-DMT), display all constellation names (`QPSK` through `256-QAM`), mark the band pilot, and print the negotiated rate. Before training completes they say the band is not negotiated yet.
- `show dsl scope` plots the echo-cancelled RX capture as a normalized waveform with relative full-scale rows; the G.lite firmware does not calibrate it to volts, so no voltage axis is claimed.
- `test tones` reports the active band plus per-tone SNR extremes.
- `test line` and `show interfaces [DSL0] [brief|counters]` report mode-aware link state, SNR, estimated attenuation and length, clock-drift estimate, error counters, and DMA/ADC counters. `clock drift` reads `not yet estimated` until MEDLEY produces one in G.lite mode.
- `show interfaces dsl 0 counters` reports superframe/frame counts, CRC/RS/HEC errors, RS-corrected bytes, ADC overruns, TX DMA stalls, RX ring slips, the last and worst-case per-symbol processing time against the 246 µs DMT symbol budget, and ATM/G.994.1 or TDD diagnostic counters.
- In G.lite mode, signal peak-to-peak, DC bias, edge rise time, preamble noise and the quiet floor are **not measured** by the firmware and are omitted / listed as not measured instead of being fabricated.

## User-plane services on the private ATM PVC

CLI text, echo probes and the bandwidth test ride the user-plane ATM PVC (VPI=0, VCI=35) inside the 48-byte cell payloads:

- **`send <text>` (1–64 bytes)** — messages up to 64 bytes are fragmented across two ATM text cells (42 payload bytes per cell) and reassembled on the peer; longer input is rejected by the CLI grammar. Delivery is reliable with **bounded retransmissions**: the sender keeps one message in flight, retransmits every 150 ms up to four times when the peer's ACK is missing, then reports the message as failed (`%ARQ-5-FAIL`) instead of retrying forever. The receiver delivers each message once, drops duplicate/out-of-order cells and re-ACKs duplicates so a lost ACK cannot stall the sender. A message in flight when the wire drops is requeued and retransmitted after the retrain; because the peer's reassembly state also restarts, delivery is **at-least-once** across retrains (a message may appear twice if its ACK was lost). 65-byte input is rejected before any side effect.
- **`test dsl ping [1-20]`** — uses the transceiver's dedicated G.992.2 echo path (ATM `PingReq`/`PingReply` cells), not ARQ text. The peer's transceiver answers directly, so probes never appear as chat messages on the peer and never consume message sequence numbers. The console matches replies by ping id and ignores stale ids.
- **`test bandwidth [start|stop]`** — a 12-second full-duplex wire test: both directions run for the whole duration. The initiator sends a `SpeedCtl(start)` cell so the peer runs its side; both modems report progress and a terminal `Complete`/`NoAcks`/`Stopped`/`LinkLost` status to their consoles (`show bandwidth`, `%SPEEDTEST-6-DONE`). A terminal report is re-sent a bounded number of times so a dropped inter-core packet cannot leave the console stuck on "Testing wire". `stop` (or Ctrl-C) propagates to the peer. TX goodput counts bytes this node put on the wire; RX goodput counts bytes this node received.
- **SPLDSL extensions (not ITU-T)** — `dial` (Slave only) sends an ARQ `/dial` message that rings the Master's piezo buzzer with the Greek OTE 425 Hz cadence, and the Master plays ETSI/OTE handshake audio during Dialing/Training. These are SPLDSL bench conveniences; G.992.2/G.994.1 defines no such user-plane ring or audio.

## Core 1 real-time budget

The G.992.2 DMT symbol period is 246.377 µs (102 samples at 414 kHz, or 68 at 276 kHz — both profiles). Core 1 paces one block exchange per symbol: `exchange_block` tops up the hardware TX ring and busy-waits for 102 new ADC samples, then `step_dmt_symbol` runs the RX FFT/FEQ/QAM demap, RS decode, CRC-8 and ATM delineation plus the TX encode/IFFT. The heaviest single-symbol work (256-pt FFT, RS decode, tone mapping) is tens of microseconds on the RP2350 at 110.4 MHz, comfortably inside the budget; the 250 ms telemetry publish is a one-shot spike of similar size. If a symbol ever overruns, the 256-sample RX ring (≈2.5 symbols of slack) resyncs and discards the backlog, which corrupts the affected cells and triggers a retrain. Two counters make this observable: **RX ring slips** counts those resyncs and **worst-case symbol time** is the boot high-water mark of per-symbol processing. Both are shown in `show interfaces dsl 0 counters`, and `test line` grades the worst-case time against the 246 µs budget (PASS ≤ 246 µs, WARN ≤ 492 µs, FAIL above). ADC FIFO overruns and TX DMA stalls remain visible as before.

## Region

The build targets G.992.2 **Annex A** with the G.994.1 A43 handshake, which is the correct variant for Greek/EU POTS lines: the downstream band is tones 32–127 (138.0–547.7 kHz) and the upstream band starts at tone 7 (30.1875 kHz), above the voice band, so no splitter is required. There is no region or annex switch in the firmware; Annex A is compiled in. Between two SPLDSL Picos, G.994.1 non-standard capability negotiation selects the 414 kHz narrowband subset (upstream tones 7–25, downstream 33–47 + pilot 64); a standards-compliant router talking to the Master gets standard full-band G.992.2 Annex A.

---

# Legacy TDD-DMT / CSS reference

The following TDD modem description and measurements apply to the SPLDSL TDD-DMT / CSS implementation. The board wiring, native build and firmware build instructions remain useful.

SPLDSL is a custom dual-core **TDD-DMT / OFDM** wireline modem (`core/libspldsl`) for **Raspberry Pi Pico 2 W (RP2350, Master, `SPLDSL-RP2350-A`)** and **Pico 2 W (RP2350, Slave, `SPLDSL-RP2350-B`)** (`firmware/pico-sdk/`), with a **Cisco IOS-like USB serial CLI** and desktop channel simulator and unit tests (`sim/`).

## Hardware Wiring (Both Boards — Differential TDD)
- **Power Decoupling**: `100 nF` (`104`) ceramic capacitor between `3V3` and `GND` close to each Pico.
- **TX+ / TX− (2-stage passive RC filter, ADC at mid node)**:
  - `GPIO12` (Pin 16, `HSTX TX+`) → `10 kΩ` → mid node `X+` (`22 pF` → `AGND`, `GPIO26 / ADC0` connected here) → `10 kΩ` → local **`Line+`** node (`22 pF` → `AGND`)
  - `GPIO13` (Pin 17, `HSTX TX-`) → `10 kΩ` → mid node `X-` (`22 pF` → `AGND`, `GPIO27 / ADC1` connected here) → `10 kΩ` → local **`Line-`** node (`22 pF` → `AGND`)
  - (Also works directly on the G.lite `330 Ω / 470 pF` front end — verified live in TDD-DMT at ~25.5 / 29.3 dB SNR, 434.2 / 328.9 kbps raw, 26/26 tones at 64-QAM, and in CSS-SF4.)
  - Driven in exact lockstep by a 32.000 MHz DMA-fed **RP2350 HSTX complementary 1-bit Sigma-Delta DAC** (`clk_hstx = 128 MHz / 4` exact integer divider, SDR `SHIFT=1`, hardware `HSTX_CTRL_BIT1_INV` complement on `GPIO13` for zero fractional edge jitter and halved DMA bandwidth; 2nd-order noise shaping runs at 1 MHz = 4× baseband sample rate feeding 32-bit PDM LUT words = 128 bits/sample); both TX pins switch to true **High-Z** (`GPIO_FUNC_NULL`, `IE=0`) during RX.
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

The transmitter drives opposite levels on GPIO12 and GPIO13 (via HSTX hardware complement) for every PDM bit. The two wires carry the differential signal and its return. At the receiver, the matched filter capacitors on opposite legs provide an AC path through the receiver’s local analog ground node (`AGND`, Pin 33). This path does not require a ground wire between boards.

During receive, the TX pins switch to high impedance. The wake detector subtracts ADC1 from ADC0. During burst reception, the firmware also compensates for the 2 µs sampling offset before subtraction. A steady voltage offset common to both inputs cancels as long as neither ADC clips.

If wake detection fails, check both raw ADC readings during the peer’s chirp for clipping near 0 or 4095. The native `test_common_mode_wake` models how clipping can hide a weak chirp. It sets the input offset directly and does not model the boards’ ground connections.

## Dual-Core & DMT/OFDM Architecture
- **Core 0**: Single-threaded TinyUSB device exposing **CDC-ACM 0** (`"SPLDSL CLI"`, Cisco IOS-like serial console) and `GPIO15` status LED.
- **Core 1** (launched via `multicore_launch_core1_with_stack()` with a 24 KB static stack): Real-time floating-point TDD-DMT/OFDM modem, DMA-overlapped streaming 32 MHz HSTX differential Sigma-Delta TX, 500 kS/s round-robin (250 kS/s/wire) differential ADC DMA RX (`48 MHz / 96`, 0 ppm) with early silence stop, 64-point real-valued floating-point FFT/IFFT (via 32-point complex core in SRAM), 12-sample cyclic prefix (48 µs), 1-tap per-subcarrier equalizer, baseband sampling-clock-offset pilot tracking, 15-bit PRBS scrambler, adaptive K=5 soft Viterbi FEC (Rate-1/2 on handshake/low-SNR, Rate-2/3 on mid-SNR, Rate-3/4 on high-SNR, Rate-5/6 supported), up to 1024-byte MAC frames, and CRC-16-CCITT.
- **Lock-free SPSC ring buffers (`__dmb()`)** bridge Core 0 ↔ Core 1.
- **SPLDSL Handshake & Master-Selected PHYs**: `Offline (Idle) → Dialing → Training (low-frequency BPSK + Rate-1/2 channel sounding, per-tone SNR measurement, Master-authoritative line profile & per-tone bit-loading: off / BPSK / QPSK / 16-QAM / 64-QAM across 26 data tones up to 513 kbps raw) → Showtime`, returning cleanly to `Offline` when the wire is unplugged. There is **no automatic PHY picking or fallback**: the default PHY is **DMT**, and the **Master** can explicitly select **Chirp Spread Spectrum (`CSS-SF4`)** (for extreme low-SNR / high-RC lines, `7.8 kbps` raw) via `dsl phy <dmt|css>`. The Slave automatically detects and locks onto whichever PHY the Master dials with.

## Showtime timing and rate changes

Both boards need matching firmware. The transmitter interpolates each 250 kHz sample into four 1 MHz density values. Second-order error feedback shapes the rounding error at that stage. Each value selects a 32-bit pulse pattern for the 32 MHz HSTX output. The sync scan, FFT, and soft Viterbi decoder run from SRAM on both boards.

A 10,240-sample capture lasts 40.96 ms. The MAC reserves 400 samples for capture timing and fits a single frame to the remaining window using the current tone profile and FEC rate. A full 1024-byte frame can carry 1014 speed-test bytes. The Master waits for a reply after TX ends, using three times the measured RTT plus 25 ms, bounded to 65–100 ms by default. An active ADC capture defers retransmission.

The base SNR thresholds for BPSK, QPSK, 16-QAM and 64-QAM are 4, 10, 17 and 24 dB respectively. Training adds the Master's configured target SNR margin (4 dB by default) before any verification backoff. The Master's target SNR margin, max modulation cap, and tone mask are propagated to the Slave during Training and Showtime SRA so link settings configured on the Master apply to both directions. Showtime upgrades require another 2.5 dB of headroom and downgrades allow a 1.5 dB dip. A single burst’s average SNR can differ from the filtered SNR of individual tones.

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
