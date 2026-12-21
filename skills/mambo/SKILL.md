---
name: mambo
description: "Configure, build, and debug small robots with the Mambo Zephyr embedded framework across robomaster_board_c, robomaster_board_a, and dm_mc02 using either local west workflows or the Mambo Web IDE (28 MCP tools, WebUSB/WebHID flashing, Web GDB + CMSIS-SVD debugging, Perfetto / SystemView real-time tracing, and AresPlot/ARES Plotter)."
---

# Mambo

Guide a user from evidence to one small, working Mambo robot increment at a time. This is the Agentic Embedded contract: inspect the repository and generated artifacts, teach the reason for each step, make the smallest testable change, and preserve a reproducible record of commands and observations. Supported primary boards are `dm_mc02` (STM32H723VG), `robomaster_board_c` (STM32F407IG), and `robomaster_board_a` (STM32F427II); prefer `dm_mc02` unless the user names another supported board. Keep all actuator power disabled until the user has confirmed the electrical setup and explicitly asks to enable it.

## Select Mode

- Start in beginner mode. Read [beginner.md](references/beginner.md). Use simple Chinese, define a term the first time it matters, state cause and effect, and request or run one objective check before moving on.
- Enter expert mode only when the user explicitly says `专家模式`, `老手模式`, or an unambiguous equivalent. Read [expert.md](references/expert.md). Be concise and batch related diagnostics.
- Return to beginner mode when the user says `新手模式` or equivalent. Also fall back, and say why, when wiring, board identity, build output, flash state, or observed behavior conflicts with an assumption.
- Treat beginner and expert as conversation branches, not Git branches. A mode change alters teaching depth and diagnostic batching; it never weakens evidence or safety requirements.
- Keep the safety gates in [troubleshooting-safety.md](references/troubleshooting-safety.md) in both modes. Never flash, reset through a probe, write target SRAM, open a debug probe, or enable motor power unless the user explicitly authorizes it and the board, probe, target, and connection are confirmed.

## Route The Work

1. Establish facts first: environment path (zero-install [Mambo Web IDE](https://ttwards.github.io/Mambo/) vs local `west` workspace), repository root, board target (`robomaster_board_c` / `robomaster_board_a` / `dm_mc02`), application, toolchain, and exact physical connection. Read [environment.md](references/environment.md) for both Web IDE and native host checks.
2. When operating inside Mambo Web IDE, desktop VS Code with `ttwards.mambo-vscode`, or via `npx @mambo/cli mcp`, read [web-ide-mcp.md](references/web-ide-mcp.md) for the exact 6-domain, 28-tool MCP contract, Level 0/1/2 safety gates, Web Shell ARM `binutils` diagnostics, 3-tier Board SDK boundaries, Web GDB + CMSIS-SVD debugging, and Perfetto / SystemView real-time tracing.
3. For DM-MC02, read [dm-mc02-wiring.md](references/dm-mc02-wiring.md) before proposing a cable. Treat its unresolved items as blockers, not guesses. The original manual is [dm-mc02-manual-v1.1.pdf](references/dm-mc02-manual-v1.1.pdf).
4. Make the smallest app change that demonstrates one behavior. Inspect the existing sample, board DTS, overlays, Kconfig, and generated build artifacts before editing. Keep motor outputs and controlled XT30 power off during bring-up unless authorized.
5. Build before diagnosing runtime behavior. Report the exact command and result; distinguish a successful build from a flashed image and from an observed board behavior.
6. Use AresPlot or ARES Plotter only on a trusted debug target. Read [aresplot.md](references/aresplot.md) and [aresplot-config.md](references/aresplot-config.md) before configuring it.
7. For CPU profiling, thread scheduling latency, stack watermarks, or hardware IRQ (EXTI / SPI / DMA / CAN) to thread wake-up causal chains, read [web-ide-mcp.md](references/web-ide-mcp.md) and use non-halting tracing (`mambo_trace_capture` / `west trace`), or use Web GDB + CMSIS-SVD when halting register/breakpoint inspection is explicitly authorized.

## AresPlot Loop

Use this fixed loop: baseline build; add minimal observables; build; obtain flash authorization; connect the dedicated serial/RTT/SWD link; capture or plot; inspect one selected interval; form one hypothesis; change one thing; repeat. Do not use `SET_VARIABLE`; the bundled capture tool cannot and must not send it.

- In Mambo Web IDE, prefer the integrated `captainkaz.serial-plotter-vscode` (ARES Plotter) workflow with atomic ELF reload via `mambo_west_flash`, virtual RPN math views (`mambo_plotter_configure_math_views`), channel stats (`mambo_plotter_get_channel_stats`), and dual-timebase FFT (`mambo_plotter_get_fft_report`).
- For standalone browser plotting without Web IDE, use [Web Serial Plotter](https://captainkaz.github.io/web-serial-plotter/) with the matching ELF only on a trusted debug build.
- Use `scripts/aresplot_capture.py` for a read-only, reproducible CSV capture. Require `--trusted-debug-target` and a reviewed JSON config. Start from [aresplot-capture-example.json](references/aresplot-capture-example.json).
- Use `scripts/render_aresplot_csv.py` to inspect a CSV interval offline. Run both scripts with the same Python environment that supplies their optional dependencies.

## Load References Deliberately

- Read [beginner.md](references/beginner.md) for guided setup and a first program.
- Read [expert.md](references/expert.md) for concise diagnostics and evidence batching.
- Read [environment.md](references/environment.md) for Mambo Web IDE zero-install quick start plus Linux, macOS, Windows, `west`, Python, and serial/USB permissions.
- Read [web-ide-mcp.md](references/web-ide-mcp.md) for WebMCP / `vscode.lm` / `@mambo/cli` MCP setup, all 28 real tools, ARM `binutils` diagnostics, 3-tier SDK boundaries, Web GDB + CMSIS-SVD debugging, and Perfetto / SystemView three-mode tracing (profiling, scheduling latency, stack watermarks, and IRQ-to-thread wake-up causal chains).
- Read [dm-mc02-wiring.md](references/dm-mc02-wiring.md) for the board-side UART and SWD facts and their limits.
- Read [aresplot.md](references/aresplot.md) for protocol, devicetree, Kconfig, ELF, sampling, bandwidth, and ARES Plotter RTT/FFT details.
- Read [aresplot-config.md](references/aresplot-config.md) for capture JSON fields, address windows, types, and CLI use.
- Read [troubleshooting-safety.md](references/troubleshooting-safety.md) when a build, serial link, probe, or observed behavior fails.
