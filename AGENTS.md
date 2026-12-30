# Repository instructions

Automatically commit and push all work to the current branch's upstream before finishing each task. Do not wait for a separate request to commit or push.

Include all changes made for the task and leave unrelated changes untouched. If the push fails, keep the local commit and report the blocker.

## CLI honesty rule

No fake commands or fake arguments in the CLI, ever. Every CLI command, subcommand, and argument must correspond to real hardware, transport-layer, or protocol behavior — never invent meaningless parameters (such as phone numbers on a direct point-to-point copper link) or simulate fake link state.

## G.994.1 / G.992.2 standards compliance (router interoperability)

Keep the ITU-T G.994.1 (A43) handshake and ITU-T G.992.2 (G.lite Annex A) initialization, framing, modulation, and Showtime behavior standards-compliant enough that a real commercial ADSL router (specifically a TP-Link TD-W8961N) can also sync to the Master (ATU-C) later.

- Do not break standard G.994.1 A43 signaling, CL/CLR/MS/ACK message framing, standard G.992.2 ATU-C/ATU-R state transitions, REVERB/SEGUE/MEDLEY/RATES/MSG/B&G wire formats, or Showtime DMT/RS/ATM framing to work around Pico-to-Pico issues.
- Any SPLDSL-specific narrow-band (414 kHz) accommodation for the Pico 2 W remote must be strictly gated on the G.994.1 SPLDSL non-standard capability negotiation so a standards-compliant router talking to the Master gets standard G.992.2 Annex A behavior.

## Console compatibility

Use Cisco IOS / IOS XE router console behavior as the reference for shared commands. Verify uncertain syntax, prompts and side effects against Cisco documentation or a real device. Keep the SPLDSL identity and describe hardware-specific differences in README.md.

- Start each USB session at user EXEC (`>`). Enforce privilege and mode before dispatch, including abbreviations, history, completion and `do`. Only `enable` enters privileged EXEC from user EXEC. Reset privileges, history, pending input, confirmations and terminal settings on reconnect. A passwordless local privilege transition provides no authentication.
- Use one grammar for execution, contextual `?` and Tab. Match case-insensitive unique prefixes, prefer exact keywords and preserve argument text. Show `<cr>` only where Enter is valid. Distinguish incomplete, ambiguous and invalid input. Align the caret with the offending input. Reject trailing words, truncation, invalid ranges, numeric suffixes and unsupported interface units before side effects.
- Preserve IOS navigation, including direct interface changes, global commands from submodes, `exit`, `end`, Ctrl-Z and `do show`. Keep successful configuration changes quiet. Test replay of the full running configuration body with CRLF, comments, both interfaces and non-default settings. Ensure commands affect the intended interface.
- Keep running and startup state separate. Require confirmation for erase, reload and counter resets. Handle cancellation, failed saves and disconnects. Treat CRLF as one Enter. Never report success for a failed operation.
- Keep standard protocol meanings. Reserve IP `ping` for actual ICMP. Put DSL peer probes under `test dsl`. Clearly label modem-specific extensions, estimates, DHCP values assigned to the host and measured counters. Never invent router functionality, credentials, traffic, timings, states or Cisco branding.
- Keep paging, filtering, help and dialogs bounded and nonblocking. Account for RP2350 SRAM, USB networking and real-time modem service. Preserve the dedicated Core 1 stack when using scratch X for console output.
- For console changes, update the README and native transcript tests. Cover accepted and rejected inputs, mode and state transitions, and side effects. Run the native suite and build both boards. When hardware testing is requested, verify each board identity, exercise both USB sessions and the copper link, and report any untested paths. Keep destructive confirmation tests on a mock store unless hardware changes are authorized.
