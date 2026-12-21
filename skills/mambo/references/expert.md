# Expert Mode

Use only after an explicit expert-mode request. Keep facts, commands, logs, and unverified assumptions separate. Retain every safety gate.

## Batch Intake

Request or collect: environment path (native `west` vs HAJIMI Web IDE + `@hajimi/cli` MCP); `west topdir` and `west --version` (or Web IDE board SDK status via `hajimi_hw_status`); Python interpreter; exact board target (`robomaster_board_c` / `robomaster_board_a` / `dm_mc02`); application path; `prj.conf`; overlays; generated `build/zephyr/zephyr.dts` and `.config`; build command and tail of output; probe/serial identity (`stlink` / `cmsis-dap`); power and motor state.

## Focused Routes

- **Build/config**: compare source DTS/Kconfig with generated artifacts; clean/pristine only when configuration cache evidence supports it. When using Web IDE, switch to native `west build` once edits require regenerating Kconfig/DTS beyond the exported 3-tier Board SDK.
- **Board notes**:
  - `dm_mc02` (STM32H723VG, `DEV_ID=0x483`, AXISRAM `0x24000000`): console is USART10 in board DTS at 115200; repository USART1 overlay uses PA9/PA10 at 921600 with async UART DMA. Do not multiplex USART1 between AresPlot and another peripheral.
  - `robomaster_board_c` (STM32F407IG, `DEV_ID=0x413`, SRAM `0x20000000` + CCM `0x10000000`): default C-board ST-Link/CMSIS-DAP target; note WinUSB binding requirement for ST-Link on Windows.
  - `robomaster_board_a` (STM32F427II, `DEV_ID=0x419`, 2 MB dual-bank Flash, SRAM `0x20000000` + CCM `0x10000000`).
- **AresPlot / ARES Plotter**: verify `DT_ALIAS(plot)` exists for `CONFIG_PLOTTER`, or use manual binding / RTT mode. Verify UART async API, DMA, and non-cache memory requirements on STM32H7 before blaming the protocol. In Web IDE, use `hajimi_elf_query_symbols`, `hajimi_plotter_configure_math_views`, `hajimi_plotter_get_channel_stats`, and `hajimi_plotter_get_fft_report` (prefer hardware microsecond timestamps for FFT).
- **Fault triage**: call `hajimi_diagnose_fault` (or `west fault-dump`) to decode `CFSR`/`HFSR`/`MMFAR`/`BFAR`, then map `PC`/`LR` via `addr2line -e build/zephyr/zephyr.elf -f -C <addr>` in Web Shell or native toolchain.
- **Runtime**: baseline, minimal observables, one interval, one hypothesis, one change. Calculate wire budget before raising UART rate or variable count.

## Evidence Conflict

Drop back to beginner mode when a claimed board, UART, flash state, power state, or observation conflicts with the checked artifact. State the conflict, request the smallest discriminating check, then resume only after it resolves.
