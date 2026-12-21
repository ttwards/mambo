// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type {
  FlashResult,
  FlashRunnerId,
  HardwareAuthMode,
  MamboCoreAdapter,
  SafetyLevel,
  SerialPlotterExtensionApi,
  SupportedBoardId,
} from './types';

export const SERIAL_PLOTTER_EXTENSION_ID = 'captainkaz.serial-plotter-vscode';

export interface UsbErrorClassification {
  category: 'busy' | 'winusb' | 'udev' | 'disconnected' | 'unauthorized' | 'unknown';
  headline: string;
  suggestions: string[];
}

/**
 * 分类 WebUSB / WebHID 异常，输出可执行的人话排障提示
 */
export function classifyUsbError(error: unknown): UsbErrorClassification {
  const raw = error instanceof Error ? `${error.name}: ${error.message}` : String(error);
  const lower = raw.toLowerCase();

  if (
    lower.includes('unable to claim interface') ||
    lower.includes('busy') ||
    lower.includes('in use') ||
    lower.includes('openocd') ||
    lower.includes('resource busy')
  ) {
    return {
      category: 'busy',
      headline: '调试探针正被其他进程或页面占用',
      suggestions: [
        '关闭其他浏览器 Tab 中的 WebUSB/ST-Link/RTT 会话。',
        '检查后台是否运行着 OpenOCD、STM32CubeProgrammer、ST-Link Utility 或 pyOCD 并退出它们。',
        '若通过 serial-plotter-vscode 查看 RTT，请通过 Mambo 的 [Build & Flash] 执行原子释放与重连。',
      ],
    };
  }

  if (
    lower.includes('access denied') ||
    lower.includes('libusb_error_access') ||
    lower.includes('winusb') ||
    (lower.includes('securityerror') && lower.includes('windows'))
  ) {
    return {
      category: 'winusb',
      headline: 'Windows 缺少 WinUSB 驱动绑定',
      suggestions: [
        '使用 Zadig 工具选择 ST-Link / CMSIS-DAP 对应 USB 接口。',
        '将驱动替换为 WinUSB 后重新插拔探针并刷新权限。',
        '注意：ST-Link V2/V3 请确认选择调试接口（而非虚拟串口或大容量存储接口）。',
      ],
    };
  }

  if (
    lower.includes('permission denied') ||
    lower.includes('udev') ||
    (lower.includes('securityerror') && !lower.includes('user gesture'))
  ) {
    return {
      category: 'udev',
      headline: 'Linux udev 权限规则缺失或未生效',
      suggestions: [
        '创建 /etc/udev/rules.d/99-mambo-probes.rules 添加 ST-Link (0483) 与 CMSIS-DAP (0d28/c251) 的 MODE="0666" / GROUP="plugdev" 规则。',
        '执行 sudo udevadm control --reload-rules && sudo udevadm trigger。',
        '拔插 USB 探针并确认当前用户已加入 plugdev 组。',
      ],
    };
  }

  if (
    lower.includes('no device selected') ||
    lower.includes('cancelled') ||
    lower.includes('user gesture')
  ) {
    return {
      category: 'unauthorized',
      headline: '未完成浏览器/系统探针授权',
      suggestions: [
        '请在由用户点击触发的操作中完成 WebUSB / WebHID 设备选择。',
        '确认浏览器地址为 HTTPS 或 http://localhost。',
      ],
    };
  }

  if (
    lower.includes('disconnected') ||
    lower.includes('transfer error') ||
    lower.includes('networkerror') ||
    lower.includes('notfounderror')
  ) {
    return {
      category: 'disconnected',
      headline: '调试探针或 SWD 连线断开',
      suggestions: [
        '检查 USB 线缆与目标板 SWDIO / SWCLK / GND / VTref 接线是否松动。',
        '确认目标板已正常供电且未处于短路保护状态。',
      ],
    };
  }

  return {
    category: 'unknown',
    headline: `硬件探针操作失败: ${raw}`,
    suggestions: ['检查探针接线、电源与浏览器控制台日志后重试。'],
  };
}

/**
 * 全局唯一硬件探针仲裁器。
 * - 统一管理与 `captainkaz.serial-plotter-vscode` 的跨插件探针协作；
 * - [Build & Flash] / [West Flash] 严格执行原子序列：
 *   suspendHardwareProbe() -> 擦写校验并复位 -> loadElf(newElf, 'zephyr.elf') -> resumeHardwareProbe()
 * - 实现三级物理硬件安全门禁 (Level 0 / Level 1 / Level 2)。
 */
export class HardwareArbiter {
  private authMode: HardwareAuthMode = 'prompt';
  private locked = false;
  private lockQueue: Array<() => void> = [];
  private usbAuthorized = false;
  private scopedPowerConfirmedDepth = 0;
  private lastFlashResult: FlashResult | null = null;
  private lastLoadedElfName: string | null = null;
  private flashLifecycleListener?: (flashing: boolean, runner: FlashRunnerId) => void;
  private flashCompletedListener?: (
    res: FlashResult,
    ctx: { board: SupportedBoardId; runner: FlashRunnerId; elfBytes?: Uint8Array }
  ) => void;

  constructor(private readonly getCoreAdapter: () => MamboCoreAdapter | undefined) {}

  /**
   * 监听物理烧录生命周期（任意入口触发 flashAtomic 都会实时通知状态栏与侧边栏）
   */
  setFlashLifecycleListener(
    listener?: (flashing: boolean, runner: FlashRunnerId) => void
  ): void {
    this.flashLifecycleListener = listener;
  }

  /**
   * 监听烧录完成事件，供上层同步记录板内当前运行的固件与 ELF 指纹
   */
  setFlashCompletedListener(
    listener?: (
      res: FlashResult,
      ctx: { board: SupportedBoardId; runner: FlashRunnerId; elfBytes?: Uint8Array }
    ) => void
  ): void {
    this.flashCompletedListener = listener;
  }

  /**
   * 仅限已通过前置断电确认模态框的内部联动流程（如 Web GDB Launch 内的调试前烧录）复用，
   * 避免同一操作连续弹出两次重复的断电确认框。
   */
  async withPowerDisconnectedConfirmed<T>(fn: () => Promise<T>): Promise<T> {
    this.scopedPowerConfirmedDepth++;
    try {
      return await fn();
    } finally {
      this.scopedPowerConfirmedDepth = Math.max(0, this.scopedPowerConfirmedDepth - 1);
    }
  }

  getAuthMode(): HardwareAuthMode {
    return this.authMode;
  }

  setAuthMode(mode: HardwareAuthMode): void {
    this.authMode = mode;
  }

  isLocked(): boolean {
    return this.locked;
  }

  isUsbAuthorized(): boolean {
    return this.usbAuthorized;
  }

  setUsbAuthorized(value: boolean): void {
    this.usbAuthorized = value;
  }

  getLastFlashResult(): FlashResult | null {
    return this.lastFlashResult;
  }

  /**
   * 获取独立示波器插件 `captainkaz.serial-plotter-vscode` 导出 API
   */
  getPlotterApi(): SerialPlotterExtensionApi | undefined {
    const ext = vscode.extensions.getExtension<SerialPlotterExtensionApi>(
      SERIAL_PLOTTER_EXTENSION_ID
    );
    if (!ext) return undefined;
    return ext.isActive ? ext.exports : undefined;
  }

  async ensurePlotterApi(): Promise<SerialPlotterExtensionApi | undefined> {
    const ext = vscode.extensions.getExtension<SerialPlotterExtensionApi>(
      SERIAL_PLOTTER_EXTENSION_ID
    );
    if (!ext) return undefined;
    if (!ext.isActive) {
      try {
        return await ext.activate();
      } catch {
        return undefined;
      }
    }
    return ext.exports;
  }

  /**
   * 三级物理硬件安全门禁：
   * - Level 0: 只读（状态查询、符号查询、文件/诊断）-> 直接放行
   * - Level 1: 烧录 / 复位 -> `session_trust` 模式下可自动放行；默认 `prompt` 每次弹窗确认
   * - Level 2: 写目标内存 / 执行控制指令 -> 无论何种模式都强制弹窗并要求确认动力电源断开
   */
  async enforceSafetyGate(
    level: SafetyLevel,
    actionLabel: string,
    initiator: 'user' | 'agent',
    explicitPowerConfirmed = false
  ): Promise<{ allowed: boolean; reason?: string }> {
    if (level === 0 || initiator === 'user') {
      return { allowed: true };
    }

    if (level === 1 && this.authMode === 'session_trust') {
      return { allowed: true };
    }

    if (level === 2) {
      const choice = await vscode.window.showWarningMessage(
        `[安全门禁 Level 2] Agent 请求执行高风险硬件操作：${actionLabel}。${explicitPowerConfirmed ? '' : '请先确认电机/XT30 动力电源已断开或已落实物理防护！'}`,
        { modal: true },
        '我已断开动力电源并允许执行'
      );
      if (choice !== '我已断开动力电源并允许执行') {
        return { allowed: false, reason: '用户未通过 Level 2 物理安全确认门禁。' };
      }
      return { allowed: true };
    }

    const choice = await vscode.window.showWarningMessage(
      `[安全门禁 Level 1] Agent 请求执行硬件操作：${actionLabel}。请先确认已断开 24V 动力电或架空车轮，是否允许？`,
      { modal: true },
      '允许本次',
      '本会话信任自动烧录'
    );
    if (choice === '允许本次') {
      return { allowed: true };
    }
    if (choice === '本会话信任自动烧录') {
      this.authMode = 'session_trust';
      return { allowed: true };
    }
    return { allowed: false, reason: '用户拒绝本次硬件操作授权。' };
  }

  /**
   * 专用目标板硬件写入安全门禁（Live Watch 变量写入 / Hex Memory 写入 / SVD 外设寄存器写入）：
   * 无论发起者为 `user` 还是 `agent`，凡未处于 `withPowerDisconnectedConfirmed` 作用域内且
   * `explicitPowerConfirmed !== true`，一律强制弹出带 24V 动力电安全提醒的原生模态确认框。
   */
  async enforceHardwareWriteGate(
    actionLabel: string,
    initiator: 'user' | 'agent',
    explicitPowerConfirmed = false
  ): Promise<{ allowed: boolean; reason?: string }> {
    if (explicitPowerConfirmed === true || this.scopedPowerConfirmedDepth > 0) {
      return { allowed: true };
    }

    if (typeof vscode.window?.showWarningMessage !== 'function') {
      return {
        allowed: false,
        reason: `已阻断硬件写入（${actionLabel}）：当前宿主不支持模态安全确认框，无法确认已断开 24V 动力电。`,
      };
    }

    const confirmBtn = '已断开 24V 动力电，确认写入';
    const actor = initiator === 'agent' ? 'Agent' : '用户';
    const choice = await vscode.window.showWarningMessage(
      `[安全写门禁 Level 2] ${actor}请求写入目标板硬件（${actionLabel}）。修改 SRAM 变量、内存或外设寄存器可能直接影响电机/执行器控制环，请确认已断开 24V 动力电或架空车轮，是否继续写入？`,
      { modal: true },
      confirmBtn
    );
    if (choice !== confirmBtn) {
      return {
        allowed: false,
        reason: `用户取消硬件写入（${actionLabel}）：未确认已断开 24V 动力电或落实物理防护。`,
      };
    }
    return { allowed: true };
  }

  private async acquireLock(): Promise<void> {
    if (!this.locked) {
      this.locked = true;
      return;
    }
    await new Promise<void>((resolve) => {
      this.lockQueue.push(resolve);
    });
    this.locked = true;
  }

  private releaseLock(): void {
    const next = this.lockQueue.shift();
    if (next) {
      next();
    } else {
      this.locked = false;
    }
  }

  /**
   * 原子烧录序列（杜绝 RTT 与烧录 USB 抢占死锁及符号地址漂移）：
   * 1. suspendHardwareProbe()
   * 2. 擦写校验并复位（@mambo/core）
   * 3. loadElf(newElf, 'zephyr.elf')
   * 4. resumeHardwareProbe()
   */
  async flashAtomic(params: {
    board: SupportedBoardId;
    runner: FlashRunnerId;
    binBytes?: Uint8Array;
    elfBytes?: Uint8Array;
    elfFileName?: string;
    swdSpeedKhz?: number;
    verify?: boolean;
    reset?: boolean;
    initiator: 'user' | 'agent';
    powerDisconnectedConfirmed?: boolean;
    onProgress?: (line: string) => void;
  }): Promise<FlashResult> {
    const powerAlreadyConfirmed =
      Boolean(params.powerDisconnectedConfirmed) || this.scopedPowerConfirmedDepth > 0;
    if (
      params.initiator === 'user' &&
      !powerAlreadyConfirmed &&
      typeof vscode.window?.showWarningMessage === 'function'
    ) {
      const confirmBtn = '已断开动力电，继续烧录';
      const choice = await vscode.window.showWarningMessage(
        `固件烧录 (${params.board} / ${params.runner}) 将暂停并复位目标板，可能中断电机控制环，请确认已断开 24V 动力电或架空车轮，是否继续烧录？`,
        { modal: true },
        confirmBtn
      );
      if (choice !== confirmBtn) {
        return {
          success: false,
          runner: params.runner,
          board: params.board,
          bytesWritten: 0,
          verified: false,
          resetIssued: false,
          durationMs: 0,
          message: '用户取消烧录（未确认断开 24V 动力电或架空车轮）。',
        };
      }
    }

    const speedSuffix =
      params.swdSpeedKhz && params.swdSpeedKhz > 0 ? ` --speed ${params.swdSpeedKhz}k` : '';
    const gate = await this.enforceSafetyGate(
      1,
      `west flash --board ${params.board} -r ${params.runner}${speedSuffix}`,
      params.initiator,
      powerAlreadyConfirmed
    );
    if (!gate.allowed) {
      return {
        success: false,
        runner: params.runner,
        board: params.board,
        bytesWritten: 0,
        verified: false,
        resetIssued: false,
        durationMs: 0,
        message: gate.reason ?? 'Safety gate blocked flash operation.',
      };
    }

    await this.acquireLock();
    const start = Date.now();
    const plotter = await this.ensurePlotterApi();
    let probeSuspended = false;
    try {
      this.flashLifecycleListener?.(true, params.runner);
    } catch {
      // 状态通知异常不得中断烧录流程
    }

    try {
      // Step 1: 暂停独立示波器插件的硬件探针
      if (plotter?.suspendHardwareProbe) {
        await plotter.suspendHardwareProbe();
        probeSuspended = true;
      }

      // Step 2: 擦写、校验并复位
      const core = this.getCoreAdapter();
      if (!core?.flashFirmware) {
        const res: FlashResult = {
          success: false,
          runner: params.runner,
          board: params.board,
          bytesWritten: 0,
          verified: false,
          resetIssued: false,
          durationMs: Date.now() - start,
          message: '硬件烧录适配器 (@mambo/core WebUSB/WebHID writer) 尚未就绪，未执行物理烧录。',
        };
        this.lastFlashResult = res;
        return res;
      }

      const flashRes = await core.flashFirmware({
        board: params.board,
        runner: params.runner,
        binBytes: params.binBytes,
        elfBytes: params.elfBytes,
        swdSpeedKhz: params.swdSpeedKhz,
        verify: params.verify ?? true,
        reset: params.reset ?? true,
        onProgress: params.onProgress,
      });
      this.usbAuthorized = flashRes.success || this.usbAuthorized;

      // Step 3: 烧录成功后立即把新 zephyr.elf 同步给示波器插件，防止地址漂移（非致命）
      if (flashRes.success && params.elfBytes && plotter?.loadElf) {
        const elfName = params.elfFileName ?? 'zephyr.elf';
        try {
          await plotter.loadElf(params.elfBytes, elfName);
          this.lastLoadedElfName = elfName;
        } catch {
          // 示波器未开启或非致命同步失败不影响已完成的烧录结果
        }
      }

      this.lastFlashResult = flashRes;
      try {
        this.flashCompletedListener?.(flashRes, {
          board: params.board,
          runner: params.runner,
          elfBytes: params.elfBytes,
        });
      } catch {
        // 完成通知异常不得掩盖烧录结果
      }
      return flashRes;
    } catch (err) {
      const classified = classifyUsbError(err);
      const res: FlashResult = {
        success: false,
        runner: params.runner,
        board: params.board,
        bytesWritten: 0,
        verified: false,
        resetIssued: false,
        durationMs: Date.now() - start,
        message: classified.headline,
        troubleshooting: classified.suggestions,
      };
      this.lastFlashResult = res;
      return res;
    } finally {
      // Step 4: 无论成功或异常，始终恢复示波器硬件探针
      if (probeSuspended && plotter?.resumeHardwareProbe) {
        try {
          await plotter.resumeHardwareProbe();
        } catch {
          // 防止 resume 异常掩盖主流程错误
        }
      }
      try {
        this.flashLifecycleListener?.(false, params.runner);
      } catch {
        // 状态通知异常不得掩盖烧录结果
      }
      this.releaseLock();
    }
  }

  async getStatus(): Promise<{
    locked: boolean;
    authMode: HardwareAuthMode;
    usbAuthorized: boolean;
    plotterAvailable: boolean;
    plotterStatus?: unknown;
    lastLoadedElfName: string | null;
    lastFlash: FlashResult | null;
  }> {
    const plotter = this.getPlotterApi();
    let plotterStatus: unknown;
    if (plotter?.getStatus) {
      try {
        plotterStatus = await plotter.getStatus();
      } catch {
        plotterStatus = { error: 'Failed to query plotter status' };
      }
    }
    return {
      locked: this.locked,
      authMode: this.authMode,
      usbAuthorized: this.usbAuthorized,
      plotterAvailable: Boolean(plotter),
      plotterStatus,
      lastLoadedElfName: this.lastLoadedElfName,
      lastFlash: this.lastFlashResult,
    };
  }
}
