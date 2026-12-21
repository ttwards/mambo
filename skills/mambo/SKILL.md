---
name: mambo
description: "Configure, build, and debug small robots with the Mambo Zephyr embedded framework across robomaster_board_c, robomaster_board_a, and dm_mc02 using either local west workflows or HAJIMI Web IDE (37 hajimi_* MCP tools, C/Zephyr AST LSP, build/pinout/Kconfig diagnostics, WebUSB/WebHID flashing, Web GDB console + CMSIS-SVD debugging, non-halting Live Watch CSV & PerfettoSQL tracing, multi-probe management, repro bundles, offline PWA, and AresPlot/ARES Plotter)."
---

# Mambo

Guide a user from evidence to one small, working Mambo robot increment at a time. This is the Agentic Embedded contract: inspect the repository and generated artifacts, teach the reason for each step, make the smallest testable change, and preserve a reproducible record of commands and observations. Supported primary boards are `dm_mc02` (STM32H723VG), `robomaster_board_c` (STM32F407IG), and `robomaster_board_a` (STM32F427II); prefer `dm_mc02` unless the user names another supported board. Keep all actuator power disabled until the user has confirmed the electrical setup and explicitly asks to enable it.

## Select Mode

- Start in beginner mode. Read [beginner.md](references/beginner.md). Use simple Chinese, define a term the first time it matters, state cause and effect, and request or run one objective check before moving on.
- Enter expert mode only when the user explicitly says `专家模式`, `老手模式`, or an unambiguous equivalent. Read [expert.md](references/expert.md). Be concise and batch related diagnostics.
- Return to beginner mode when the user says `新手模式` or equivalent. Also fall back, and say why, when wiring, board identity, build output, flash state, or observed behavior conflicts with an assumption.
- Treat beginner and expert as conversation branches, not Git branches. A mode change alters teaching depth and diagnostic batching; it never weakens evidence or safety requirements.
- Keep the safety gates in [troubleshooting-safety.md](references/troubleshooting-safety.md) in both modes. Never flash, reset through a probe, write target SRAM/memory/peripheral registers (including SVD register writes, Hex Memory writes, SWD symbol writes, or Live Watch online writes), open a debug probe, or enable motor power unless the user explicitly authorizes it and the board, probe serial number, target, and connection are confirmed.

## Route The Work

1. Establish facts first: environment path (zero-install offline-capable PWA [HAJIMI Web IDE](https://captainkaz.github.io/hajimi/) vs local `west` workspace), repository root, board target (`robomaster_board_c` / `robomaster_board_a` / `dm_mc02`), application, toolchain, and exact physical connection (in multi-probe setups, verify target probe serial number first with `hajimi_probe_manage` / `west probe list`). Read [environment.md](references/environment.md) for both Web IDE and native host checks.
2. When operating inside HAJIMI Web IDE, desktop VS Code with `captainkaz.hajimi-vscode`, or via `npx @hajimi/cli mcp`, read [web-ide-mcp.md](references/web-ide-mcp.md) (or the plain-text live guide at `https://captainkaz.github.io/hajimi/ai-connect.txt` / `/llms.txt`) for the exact 6-domain, 37-tool `hajimi_*` MCP contract, Level 0/1/2 safety gates, Web Shell ARM `binutils` diagnostics, 3-tier Board SDK + conditional `lib/` & upstream Zephyr fallback compilation, offline PWA (`sw-offline.js` + `hajimi.precacheOfflinePwa`, zero COOP/COEP), Web GDB console (`hajimi_debug_session`) + CMSIS-SVD debugging, and Perfetto / SystemView tracing + PerfettoSQL (`hajimi_trace_query`).
   - Code navigation & SDK overrides: use `hajimi_lsp_query` across Mambo + the lazy-loaded Zephyr/HAL tree (`zephyr/`, `modules/`, `sdk/generated/`) for definitions, references, `CONFIG_*`, and `DT_NODELABEL`; if an upstream Zephyr/HAL driver must be patched, unlock it via SDK Override (`west override unlock` / `export-patch`) to produce an isolated `.patch` without polluting Mambo main-repo PRs.
   - Pre/post-build static diagnostics & config: combine `hajimi_dts_pinout` (pinmux & conflict review), `hajimi_kconfig_edit` (`prj.conf` hot edit & regeneration), and `hajimi_build_analyze` (Flash/RAM regions, top-N symbols, stack risks).
   - Multi-probe & repro collaboration: verify or bind probe serials with `hajimi_probe_manage` before hardware actions, and package/verify shareable diagnostic snapshots (`.mambo-repro.json` or `?repro=` URL) with `hajimi_repro_bundle`.
3. For DM-MC02, read [dm-mc02-wiring.md](references/dm-mc02-wiring.md) before proposing a cable. Treat its unresolved items as blockers, not guesses. The original manual is [dm-mc02-manual-v1.1.pdf](references/dm-mc02-manual-v1.1.pdf).
4. Make the smallest app change that demonstrates one behavior. Inspect the existing sample, board DTS, overlays, Kconfig, and generated build artifacts before editing. Keep motor outputs and controlled XT30 power off during bring-up unless authorized.
5. Build before diagnosing runtime behavior. Report the exact command and result; distinguish a successful build from a flashed image and from an observed board behavior.
6. Use AresPlot or ARES Plotter only on a trusted debug target. Read [aresplot.md](references/aresplot.md) and [aresplot-config.md](references/aresplot-config.md) before configuring it.
7. For live non-halting variable observation, fault backtraces, CPU profiling, thread scheduling latency, stack watermarks, or hardware IRQ (EXTI / SPI / DMA / CAN) to thread wake-up causal chains, read [web-ide-mcp.md](references/web-ide-mcp.md) and use `hajimi_live_watch` (read/sample/`export_csv` L0; online writes require Level 2 physical-safety confirmation), `hajimi_diagnose_fault` (Crash Inspector fault registers + ARMv7-M stack-frame backtrace), or non-halting tracing (`hajimi_trace_capture` + read-only PerfettoSQL `hajimi_trace_query` / `west trace`), and use `hajimi_debug_session` (Web GDB console/MI + disassembly + CMSIS-SVD) only when halting register/breakpoint inspection is explicitly authorized.

## AresPlot Loop

Use this fixed loop: baseline build; add minimal observables; build; obtain flash authorization; connect the dedicated serial/RTT/SWD link; capture or plot; inspect one selected interval; form one hypothesis; change one thing; repeat. Do not use `SET_VARIABLE`; the bundled capture tool cannot and must not send it.

- In HAJIMI Web IDE, prefer the integrated `captainkaz.serial-plotter-vscode` (ARES Plotter) workflow with atomic ELF reload via `hajimi_west_flash`, virtual RPN math views (`hajimi_plotter_configure_math_views`), channel stats (`hajimi_plotter_get_channel_stats`), and dual-timebase FFT (`hajimi_plotter_get_fft_report`).
- For standalone browser plotting without Web IDE, use [Web Serial Plotter](https://captainkaz.github.io/web-serial-plotter/) with the matching ELF only on a trusted debug build.
- Use `scripts/aresplot_capture.py` for a read-only, reproducible CSV capture. Require `--trusted-debug-target` and a reviewed JSON config. Start from [aresplot-capture-example.json](references/aresplot-capture-example.json).
- Use `scripts/render_aresplot_csv.py` to inspect a CSV interval offline. Run both scripts with the same Python environment that supplies their optional dependencies.

## Load References Deliberately

- Read [beginner.md](references/beginner.md) for guided setup and a first program.
- Read [expert.md](references/expert.md) for concise diagnostics and evidence batching.
- Read [environment.md](references/environment.md) for HAJIMI Web IDE zero-install quick start plus Linux, macOS, Windows, `west`, Python, and serial/USB permissions.
- Read [web-ide-mcp.md](references/web-ide-mcp.md) for WebMCP / `vscode.lm` / `@hajimi/cli` MCP setup, all 37 real `hajimi_*` tools, LSP navigation across Mambo + lazy-loaded Zephyr/HAL tree & SDK Override patches, build/pinout/Kconfig diagnostics, non-halting Live Watch (with CSV export), Crash Inspector backtrace, multi-probe management, repro bundles, offline PWA & 3-tier SDK boundaries, ARM `binutils` diagnostics, Web GDB console (`hajimi_debug_session`) + CMSIS-SVD debugging, and Perfetto / SystemView tracing + PerfettoSQL (`hajimi_trace_query`).
- Read [dm-mc02-wiring.md](references/dm-mc02-wiring.md) for the board-side UART and SWD facts and their limits.
- Read [aresplot.md](references/aresplot.md) for protocol, devicetree, Kconfig, ELF, sampling, bandwidth, and ARES Plotter RTT/FFT details.
- Read [aresplot-config.md](references/aresplot-config.md) for capture JSON fields, address windows, types, and CLI use.
- Read [troubleshooting-safety.md](references/troubleshooting-safety.md) when a build, serial link, probe, or observed behavior fails.
