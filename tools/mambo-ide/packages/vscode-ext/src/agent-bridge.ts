// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import { MamboFsProvider, normalizeMamboPath } from './mambo-fs-provider';
import { HardwareArbiter } from './hardware-arbiter';
import { MamboWestTerminal } from './west-terminal';
import { CSymbolIndexer } from './c-symbol-indexer';
import {
  SUPPORTED_BOARDS,
  type BuildOptLevel,
  type FlashRunnerId,
  type MamboCoreAdapter,
  type SafetyLevel,
  type SupportedBoardId,
} from './types';

export interface McpToolDefinition {
  name: string;
  domain: 'fs' | 'editor' | 'build' | 'hw' | 'plotter' | 'workflow';
  description: string;
  safetyLevel: SafetyLevel;
  inputSchema: {
    type: 'object';
    properties: Record<string, unknown>;
    required?: string[];
  };
}

export interface McpToolCallResult {
  isError?: boolean;
  content: Array<{ type: 'text'; text: string }>;
}

export interface MamboMcpRouterOptions {
  queryLsp?: (params: Record<string, unknown>) => Promise<unknown>;
  analyzeBuild?: (params: Record<string, unknown>) => Promise<unknown>;
  analyzePinout?: (params: Record<string, unknown>) => Promise<unknown>;
  editKconfig?: (params: Record<string, unknown>) => Promise<unknown>;
  liveWatchAction?: (params: Record<string, unknown>, initiator: 'agent' | 'user') => Promise<unknown>;
  manageProbes?: (params: Record<string, unknown>) => Promise<unknown>;
  reproBundleAction?: (params: Record<string, unknown>) => Promise<unknown>;
}

/**
 * 6 大域 35 个 MCP 工具权威定义
 */
export const MAMBO_MCP_TOOLS: readonly McpToolDefinition[] = [
  // ---- 域 1: 文件系统 (8) ----
  {
    name: 'mambo_fs_tree',
    domain: 'fs',
    description: '列出 mambo-fs 工作区目录树结构。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        path: { type: 'string', description: '起始相对路径，默认为根目录' },
        maxDepth: { type: 'number', description: '最大展开深度，默认 4' },
      },
    },
  },
  {
    name: 'mambo_fs_read_file',
    domain: 'fs',
    description: '读取工作区指定文本文件内容。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        path: { type: 'string' },
        startLine: { type: 'number' },
        endLine: { type: 'number' },
      },
      required: ['path'],
    },
  },
  {
    name: 'mambo_fs_write_file',
    domain: 'fs',
    description: '创建或覆盖工作区指定文件内容。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        path: { type: 'string' },
        content: { type: 'string' },
      },
      required: ['path', 'content'],
    },
  },
  {
    name: 'mambo_fs_edit_file',
    domain: 'fs',
    description: '对工作区文件执行精确文本替换编辑。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        path: { type: 'string' },
        oldText: { type: 'string' },
        newText: { type: 'string' },
        replaceAll: { type: 'boolean' },
      },
      required: ['path', 'oldText', 'newText'],
    },
  },
  {
    name: 'mambo_fs_move_or_delete',
    domain: 'fs',
    description: '重命名/移动或删除工作区中的文件或目录。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['move', 'delete'] },
        path: { type: 'string' },
        targetPath: { type: 'string' },
        recursive: { type: 'boolean' },
      },
      required: ['action', 'path'],
    },
  },
  {
    name: 'mambo_fs_search',
    domain: 'fs',
    description: '在工作区执行内存级文本或正则 grep 搜索。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        pattern: { type: 'string' },
        isRegex: { type: 'boolean' },
        caseSensitive: { type: 'boolean' },
        pathPrefix: { type: 'string' },
        maxResults: { type: 'number' },
      },
      required: ['pattern'],
    },
  },
  {
    name: 'mambo_fs_export_patch',
    domain: 'fs',
    description: '导出工作区相对基线的 unified diff 补丁。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        paths: { type: 'array', items: { type: 'string' } },
      },
    },
  },
  {
    name: 'mambo_fs_apply_patch',
    domain: 'fs',
    description: '应用标准 unified diff 补丁到工作区。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        patch: { type: 'string' },
      },
      required: ['patch'],
    },
  },

  // ---- 域 2: 编辑器与诊断 (3) ----
  {
    name: 'mambo_editor_get_context',
    domain: 'editor',
    description: '获取当前活动编辑器文件、光标位置、选区与已打开文档列表。',
    safetyLevel: 0,
    inputSchema: { type: 'object', properties: {} },
  },
  {
    name: 'mambo_editor_open_location',
    domain: 'editor',
    description: '在编辑器中打开指定文件并跳转到指定行列。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        path: { type: 'string' },
        line: { type: 'number' },
        column: { type: 'number' },
      },
      required: ['path'],
    },
  },
  {
    name: 'mambo_editor_get_diagnostics',
    domain: 'editor',
    description: '获取当前 VS Code 诊断集合（含 Wasm -fsyntax-only C 诊断）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        path: { type: 'string' },
      },
    },
  },

  // ---- 域 3: 构建与终端 (3) ----
  {
    name: 'mambo_list_targets',
    domain: 'build',
    description: '列出支持的开发板、烧录器与可用 Mambo 应用目录。',
    safetyLevel: 0,
    inputSchema: { type: 'object', properties: {} },
  },
  {
    name: 'mambo_west_build',
    domain: 'build',
    description: '在 Mambo West 终端回显并执行真实 west build 构建（支持 --debug、--opt/--opt-all 与 --tracing SystemView SDK）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        app: { type: 'string' },
        board: { type: 'string', enum: ['robomaster_board_c', 'dm_mc02', 'robomaster_board_a'] },
        pristine: { type: 'boolean' },
        debug: { type: 'boolean' },
        optLevel: { type: 'string', enum: ['default', 'Og', 'O0', 'O2', 'Os'] },
        optAll: { type: 'boolean', description: '连同底层 Zephyr/HAL/驱动一并按 optLevel 全源码重编并缓存' },
        tracing: { type: 'boolean' },
        verbose: { type: 'boolean' },
        extraOverlay: { type: 'string' },
        extraConf: { type: 'string' },
      },
    },
  },
  {
    name: 'mambo_terminal_run',
    domain: 'build',
    description: '在 Mambo West 交互终端执行命令并返回输出。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        command: { type: 'string' },
      },
      required: ['command'],
    },
  },

  // ---- 域 4: 硬件与符号 (6) ----
  {
    name: 'mambo_hw_status',
    domain: 'hw',
    description: '查询硬件探针锁状态、授权模式、示波器连接与最近烧录结果（Level 0 只读）。',
    safetyLevel: 0,
    inputSchema: { type: 'object', properties: {} },
  },
  {
    name: 'mambo_west_flash',
    domain: 'hw',
    description: '原子化执行 west flash（暂停示波器探针 -> 烧录校验复位 -> loadElf -> 恢复探针，支持 SWD 频率、回读校验与复位开关，Level 1 安全门禁）。',
    safetyLevel: 1,
    inputSchema: {
      type: 'object',
      properties: {
        board: { type: 'string', enum: ['robomaster_board_c', 'dm_mc02', 'robomaster_board_a'] },
        runner: { type: 'string', enum: ['stlink', 'cmsis-dap'] },
        swdSpeedKhz: { type: 'number', description: '可选 SWD 频率 (kHz，0 或省略为 Auto，常用 4000/1800/950/480/240/125)' },
        verify: { type: 'boolean', description: '是否执行 100% 字节级回读校验（默认 true）' },
        reset: { type: 'boolean', description: '烧录完成后是否自动软复位运行（默认 true）' },
      },
    },
  },
  {
    name: 'mambo_hw_control',
    domain: 'hw',
    description: '执行硬件控制指令（如 reset / halt / resume），受 Level 2 物理安全门禁保护。',
    safetyLevel: 2,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['reset', 'halt', 'resume', 'custom'] },
        powerDisconnectedConfirmed: { type: 'boolean' },
        params: { type: 'object' },
      },
      required: ['action'],
    },
  },
  {
    name: 'mambo_elf_query_symbols',
    domain: 'hw',
    description: '查询最近构建生成的 zephyr.elf 符号表（名称、地址、大小、段名，Level 0 只读）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        filter: { type: 'string' },
        limit: { type: 'number' },
      },
    },
  },
  {
    name: 'mambo_swd_access_symbol',
    domain: 'hw',
    description: '通过 SWD 读取（Level 0）或写入（Level 2 强门禁）目标 SRAM 符号值。',
    safetyLevel: 2,
    inputSchema: {
      type: 'object',
      properties: {
        mode: { type: 'string', enum: ['read', 'write'] },
        address: { type: 'number' },
        size: { type: 'number' },
        type: { type: 'string' },
        value: {},
        powerDisconnectedConfirmed: { type: 'boolean' },
      },
      required: ['mode', 'address', 'size'],
    },
  },
  {
    name: 'mambo_target_io',
    domain: 'hw',
    description: '读取（Level 0）或写入（Level 2）目标板 UART/RTT 控制台 IO。',
    safetyLevel: 2,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['read', 'write'] },
        payload: { type: 'string' },
        powerDisconnectedConfirmed: { type: 'boolean' },
      },
      required: ['action'],
    },
  },

  // ---- 域 5: 示波器跨插件代理 (4) ----
  {
    name: 'mambo_plotter_session',
    domain: 'plotter',
    description: '跨插件代理给 serial-plotter-vscode：打开或查询 RTT/Serial 示波器会话。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['open', 'status', 'suspend', 'resume'] },
        mode: { type: 'string', enum: ['rtt', 'serial', 'swd'] },
        board: { type: 'string' },
        baudRate: { type: 'number' },
      },
      required: ['action'],
    },
  },
  {
    name: 'mambo_plotter_configure_math_views',
    domain: 'plotter',
    description: '跨插件代理给 serial-plotter-vscode：配置示波器数学运算/波形视图。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        config: { type: 'object' },
      },
      required: ['config'],
    },
  },
  {
    name: 'mambo_plotter_get_channel_stats',
    domain: 'plotter',
    description: '跨插件代理给 serial-plotter-vscode：读取通道统计指标（均值/极值/RMS/抖动）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        channels: { type: 'array', items: { type: 'string' } },
      },
    },
  },
  {
    name: 'mambo_plotter_get_fft_report',
    domain: 'plotter',
    description: '跨插件代理给 serial-plotter-vscode：读取指定通道 FFT 频谱报告。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        channel: { type: 'string' },
        options: { type: 'object' },
      },
      required: ['channel'],
    },
  },

  // ---- 域 6: 诊断与协作 (4) ----
  {
    name: 'mambo_diagnose_fault',
    domain: 'workflow',
    description: '读取并解码 Cortex-M Fault 寄存器 (CFSR/HFSR/MMFAR/BFAR) 输出排障建议。',
    safetyLevel: 0,
    inputSchema: { type: 'object', properties: {} },
  },
  {
    name: 'mambo_trace_capture',
    domain: 'workflow',
    description:
      '非停核采集 Cortex-M 实时追踪（Mode A 零改动 SWD 线程/栈水位/IRQ/热点、Mode B mambo_trace.h 纳秒埋点、Mode C SystemView RTT），自动注入 Perfetto UI 并返回结构化诊断摘要（Level 0 只读）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        app: { type: 'string', description: '必填：显式指定待分析的目标 App 目录（如 samples/motor/dji_m3508_demo）' },
        mode: {
          type: 'string',
          enum: ['swd-kernel', 'mambo-ring', 'sysview-rtt'],
          description: '采集模式：swd-kernel（默认零改动）、mambo-ring（纳秒埋点）、sysview-rtt（SystemView 内核流）',
        },
        durationMs: { type: 'number', description: '采集时长（毫秒，默认 3000，上限 30000）' },
        watchSymbols: {
          type: 'array',
          items: { type: 'string' },
          description: '可选：同轴 SWD 监视变量名列表（可带类型后缀如 g_yaw:f32）',
        },
      },
      required: ['app'],
    },
  },
  {
    name: 'mambo_run_precommit',
    domain: 'workflow',
    description: '运行内置 pre-commit 静态规范检查（SPDX、LF 换行、尾随空白）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        allFiles: { type: 'boolean' },
      },
    },
  },
  {
    name: 'mambo_git_create_pr',
    domain: 'workflow',
    description: '基于 SecretStorage Fine-grained PAT 直调 GitHub API Fork -> Tree -> PR。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        repo: { type: 'string' },
        base: { type: 'string' },
        branch: { type: 'string' },
        title: { type: 'string' },
        body: { type: 'string' },
      },
      required: ['title'],
    },
  },

  // ---- 扩展能力: LSP / 构建与引脚分析 / Kconfig / Live Watch / 探针与复现包 (7) ----
  {
    name: 'mambo_lsp_query',
    domain: 'editor',
    description:
      '通过内置 Clangd/Wasm LSP 与符号引擎查询定义、声明、实现、悬停文档、补全、签名提示、文档/工作区符号与引用（Level 0 只读）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        action: {
          type: 'string',
          enum: [
            'definition',
            'declaration',
            'implementation',
            'hover',
            'completion',
            'signatureHelp',
            'documentSymbols',
            'workspaceSymbols',
            'references',
          ],
        },
        path: { type: 'string' },
        line: { type: 'number', description: '0-based line index' },
        column: { type: 'number', description: '0-based column index' },
        query: { type: 'string' },
        limit: { type: 'number' },
      },
      required: ['action'],
    },
  },
  {
    name: 'mambo_build_analyze',
    domain: 'build',
    description:
      '分析最近构建的 zephyr.elf 内存占用（Flash/RAM 分区、段分布与 Top-N 体积符号排行，Level 0 只读）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        board: { type: 'string', enum: ['robomaster_board_c', 'dm_mc02', 'robomaster_board_a'] },
        topN: { type: 'number' },
      },
    },
  },
  {
    name: 'mambo_dts_pinout',
    domain: 'hw',
    description:
      '查询目标开发板 DeviceTree 引脚复用映射、外设分类与引脚冲突检测结果（Level 0 只读）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        board: { type: 'string' },
        category: { type: 'string' },
        conflictsOnly: { type: 'boolean' },
      },
    },
  },
  {
    name: 'mambo_kconfig_edit',
    domain: 'build',
    description:
      '浏览、搜索或修改应用 Kconfig (prj.conf) 配置项，并支持按需重新生成构建配置（Level 0）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['list', 'search', 'apply'] },
        app: { type: 'string' },
        query: { type: 'string' },
        edits: { type: 'object' },
        regenerate: { type: 'boolean' },
      },
      required: ['action'],
    },
  },
  {
    name: 'mambo_live_watch',
    domain: 'hw',
    description:
      '管理非停核 SWD Live Watch 实时监视变量：列表/增删/采样（Level 0 只读）或在线改写目标变量值（Level 2 物理安全强门禁）。',
    safetyLevel: 2,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['list', 'add', 'remove', 'sample', 'write'] },
        expression: { type: 'string' },
        type: {
          type: 'string',
          enum: ['u8', 'i8', 'u16', 'i16', 'u32', 'i32', 'f32', 'f64', 'bool', 'hex32'],
        },
        value: { type: ['string', 'number', 'boolean'] },
        runner: { type: 'string', enum: ['stlink', 'cmsis-dap'] },
        board: { type: 'string' },
        powerDisconnectedConfirmed: { type: 'boolean' },
      },
      required: ['action'],
    },
  },
  {
    name: 'mambo_probe_manage',
    domain: 'hw',
    description: '枚举、切换或别名标记已授权的 ST-Link / CMSIS-DAP 调试探针（Level 0）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['list', 'select', 'alias'] },
        kind: { type: 'string', enum: ['stlink', 'cmsis-dap'] },
        probeId: { type: 'string' },
        alias: { type: 'string' },
      },
      required: ['action'],
    },
  },
  {
    name: 'mambo_repro_bundle',
    domain: 'workflow',
    description:
      '导出或解析一键可复现现场分享包（含补丁、构建与诊断摘要及可选追踪数据，Level 0）。',
    safetyLevel: 0,
    inputSchema: {
      type: 'object',
      properties: {
        action: { type: 'string', enum: ['export', 'inspect'] },
        title: { type: 'string' },
        notes: { type: 'string' },
        includeTrace: { type: 'boolean' },
        bundleJson: { type: 'string' },
      },
      required: ['action'],
    },
  },
];

function okJson(payload: unknown): McpToolCallResult {
  return {
    content: [{ type: 'text', text: JSON.stringify(payload, null, 2) }],
  };
}

function errJson(message: string, details?: unknown): McpToolCallResult {
  return {
    isError: true,
    content: [{ type: 'text', text: JSON.stringify({ error: message, details }, null, 2) }],
  };
}

function failJson(payload: { ok: false; error: string; [key: string]: unknown }): McpToolCallResult {
  return {
    isError: true,
    content: [{ type: 'text', text: JSON.stringify(payload, null, 2) }],
  };
}

function wrapHandlerResult(result: unknown): McpToolCallResult {
  if (result && typeof result === 'object' && (result as Record<string, unknown>).ok === false) {
    return {
      isError: true,
      content: [{ type: 'text', text: JSON.stringify(result, null, 2) }],
    };
  }
  return okJson(result === undefined ? { ok: true } : result);
}

function generateSessionId(): string {
  return `mambo-sess-${Math.random().toString(36).slice(2, 10)}`;
}

/**
 * 统一 MCP 路由器 (`MamboMcpRouter`)：
 * - 实现 6 大域 35 个 MCP 工具
 * - 统一执行 Level 0/1/2 三级物理硬件安全门禁
 * - 同时接入 3 条通道：
 *   1. 页内 WebMCP：`BroadcastChannel('mambo-mcp')`
 *   2. 桌面端 `vscode.lm.registerTool`
 *   3. Loopback WebSocket Client 自动重连 `ws://127.0.0.1:17890`
 */
export class MamboMcpRouter implements vscode.Disposable {
  private readonly sessionId = generateSessionId();
  private readonly disposables: vscode.Disposable[] = [];
  private broadcastChannel: BroadcastChannel | null = null;
  private ws: WebSocket | null = null;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private reconnectAttempt = 0;
  private disposed = false;
  private routerOptions: MamboMcpRouterOptions;
  private traceHost?: {
    openPanel(opts?: { mode?: 'swd-kernel' | 'mambo-ring' | 'sysview-rtt'; app?: string }): Promise<void>;
    startCapture(opts?: {
      mode?: 'swd-kernel' | 'mambo-ring' | 'sysview-rtt';
      app?: string;
      durationMs?: number;
      watchSymbols?: string[];
    }): Promise<Record<string, unknown> | undefined>;
  };

  constructor(
    private readonly fs: MamboFsProvider,
    private readonly arbiter: HardwareArbiter,
    private readonly terminal: MamboWestTerminal,
    private readonly indexer: CSymbolIndexer,
    private readonly getCoreAdapter: () => MamboCoreAdapter | undefined,
    private readonly getDefaults: () => {
      app: string;
      board: SupportedBoardId;
      runner: FlashRunnerId;
      swdSpeedKhz?: number;
      flashVerify?: boolean;
      flashReset?: boolean;
      optLevel?: BuildOptLevel;
      optAll?: boolean;
    },
    private readonly wsUrl = 'ws://127.0.0.1:17890',
    options?: MamboMcpRouterOptions
  ) {
    this.routerOptions = options ? { ...options } : {};
  }

  setRouterOptions(options: MamboMcpRouterOptions): void {
    this.routerOptions = { ...this.routerOptions, ...options };
  }

  setPerfettoTraceHost(
    host:
      | {
          openPanel(opts?: { mode?: 'swd-kernel' | 'mambo-ring' | 'sysview-rtt'; app?: string }): Promise<void>;
          startCapture(opts?: {
            mode?: 'swd-kernel' | 'mambo-ring' | 'sysview-rtt';
            app?: string;
            durationMs?: number;
            watchSymbols?: string[];
          }): Promise<unknown>;
        }
      | undefined
  ): void {
    this.traceHost = host as typeof this.traceHost;
  }

  getTools(): readonly McpToolDefinition[] {
    return MAMBO_MCP_TOOLS;
  }

  getSessionId(): string {
    return this.sessionId;
  }

  startAllTransports(): void {
    this.startBroadcastChannel();
    this.registerVsCodeLmTools();
    this.connectLoopbackWebSocket();
  }

  dispose(): void {
    this.disposed = true;
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    try {
      this.ws?.close();
    } catch {
      // ignore
    }
    this.ws = null;
    try {
      this.broadcastChannel?.close();
    } catch {
      // ignore
    }
    this.broadcastChannel = null;
    for (const d of this.disposables) d.dispose();
  }

  // ---- 通道 1: 页内 WebMCP BroadcastChannel('mambo-mcp') ----
  private startBroadcastChannel(): void {
    if (typeof BroadcastChannel === 'undefined') return;
    const ch = new BroadcastChannel('mambo-mcp');
    this.broadcastChannel = ch;

    const announce = () => {
      ch.postMessage({
        type: 'tools.sync',
        tools: MAMBO_MCP_TOOLS,
      });
      ch.postMessage({
        type: 'session_announce',
        sessionId: this.sessionId,
        usbAuthorized: this.arbiter.isUsbAuthorized(),
        focused: typeof document !== 'undefined' ? document.hasFocus() : true,
        board: this.getDefaults().board,
      });
    };

    ch.onmessage = async (event: MessageEvent<Record<string, unknown>>) => {
      const msg = event.data;
      if (!msg || typeof msg !== 'object') return;
      const reqId = msg.id;

      if (msg.type === 'host.ready' || msg.type === 'ping') {
        announce();
        return;
      }

      if (msg.type === 'list_tools') {
        ch.postMessage({ type: 'response', id: reqId, result: { tools: MAMBO_MCP_TOOLS } });
        return;
      }

      if ((msg.type === 'tool.call' || msg.type === 'call_tool') && typeof msg.name === 'string') {
        const callArgs = ((msg.args ?? msg.arguments) as Record<string, unknown>) ?? {};
        try {
          const result = await this.invokeTool(msg.name, callArgs);
          if (msg.type === 'tool.call') {
            ch.postMessage({ type: 'tool.result', id: reqId, result });
          } else {
            ch.postMessage({ type: 'response', id: reqId, result });
          }
        } catch (err) {
          const errText = err instanceof Error ? err.message : String(err);
          if (msg.type === 'tool.call') {
            ch.postMessage({ type: 'tool.result', id: reqId, error: errText });
          } else {
            ch.postMessage({ type: 'response', id: reqId, result: errJson(errText) });
          }
        }
      }
    };

    announce();
  }

  // ---- 通道 2: 桌面端 vscode.lm.registerTool ----
  private registerVsCodeLmTools(): void {
    const lm = (vscode as unknown as {
      lm?: {
        registerTool?: (
          name: string,
          tool: {
            invoke: (
              options: { input?: Record<string, unknown> },
              token: vscode.CancellationToken
            ) => Promise<unknown>;
          }
        ) => vscode.Disposable;
      };
    }).lm;

    if (!lm?.registerTool) return;

    const LanguageModelToolResultCtor = (vscode as unknown as {
      LanguageModelToolResult?: new (parts: unknown[]) => unknown;
    }).LanguageModelToolResult;
    const LanguageModelTextPartCtor = (vscode as unknown as {
      LanguageModelTextPart?: new (text: string) => unknown;
    }).LanguageModelTextPart;

    const contributedRaw = vscode.extensions.getExtension('ttwards.mambo-vscode')?.packageJSON?.contributes?.languageModelTools;
    const contributedNames = new Set<string>(
      Array.isArray(contributedRaw)
        ? contributedRaw.map((t: { name?: string }) => String(t?.name ?? '')).filter(Boolean)
        : []
    );

    for (const def of MAMBO_MCP_TOOLS) {
      if (contributedNames.size > 0 && !contributedNames.has(def.name)) continue;
      try {
        const disp = lm.registerTool(def.name, {
          invoke: async (options) => {
            const res = await this.invokeTool(def.name, options.input ?? {});
            const text = res.content.map((c) => c.text).join('\n');
            if (LanguageModelToolResultCtor && LanguageModelTextPartCtor) {
              return new LanguageModelToolResultCtor([new LanguageModelTextPartCtor(text)]);
            }
            return res;
          },
        });
        this.disposables.push(disp);
      } catch {
        // 某些宿主版本可能未声明 package.json languageModelTools，忽略单个注册异常
      }
    }
  }

  // ---- 通道 3: Loopback WebSocket Client 自动重连 ws://127.0.0.1:17890 ----
  private connectLoopbackWebSocket(): void {
    if (this.disposed || typeof WebSocket === 'undefined') return;
    try {
      const ws = new WebSocket(this.wsUrl);
      this.ws = ws;

      ws.onopen = () => {
        this.reconnectAttempt = 0;
        this.sendWs({
          type: 'register',
          sessionId: this.sessionId,
          usbAuthorized: this.arbiter.isUsbAuthorized(),
          focused: typeof document !== 'undefined' ? document.hasFocus() : true,
          board: this.getDefaults().board,
          toolsCount: MAMBO_MCP_TOOLS.length,
        });
      };

      ws.onmessage = async (event) => {
        let msg: Record<string, unknown>;
        try {
          msg = JSON.parse(String(event.data)) as Record<string, unknown>;
        } catch {
          return;
        }
        const id = msg.id;
        if (msg.method === 'tools/list') {
          this.sendWs({ id, result: { tools: MAMBO_MCP_TOOLS } });
          return;
        }
        if (msg.method === 'tools/call') {
          const params = (msg.params as Record<string, unknown>) ?? {};
          const name = String(params.name ?? '');
          const args = (params.arguments as Record<string, unknown>) ?? {};
          const result = await this.invokeTool(name, args);
          this.sendWs({ id, result });
        }
      };

      ws.onerror = () => {
        // onclose 会处理退避重连
      };

      ws.onclose = () => {
        this.ws = null;
        if (this.disposed) return;
        const delayMs = Math.min(30_000, 1000 * Math.pow(2, this.reconnectAttempt++));
        this.reconnectTimer = setTimeout(() => this.connectLoopbackWebSocket(), delayMs);
      };
    } catch {
      const delayMs = Math.min(30_000, 1000 * Math.pow(2, this.reconnectAttempt++));
      this.reconnectTimer = setTimeout(() => this.connectLoopbackWebSocket(), delayMs);
    }
  }

  private sendWs(payload: unknown): void {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(payload));
    }
  }

  // ---- 统一工具分发 + 三级安全门禁 ----
  async invokeTool(name: string, args: Record<string, unknown>): Promise<McpToolCallResult> {
    const def = MAMBO_MCP_TOOLS.find((t) => t.name === name);
    if (!def) {
      return errJson(`Unknown MCP tool: ${name}`);
    }

    try {
      switch (name) {
        // 域 1: 文件系统
        case 'mambo_fs_tree':
          return okJson({
            mode: this.fs.getWorkspaceMode(),
            tree: this.fs.listTree(String(args.path ?? ''), Number(args.maxDepth ?? 4)),
          });

        case 'mambo_fs_read_file': {
          const path = normalizeMamboPath(String(args.path ?? ''));
          const text = this.fs.readTextFile(path);
          if (args.startLine !== undefined || args.endLine !== undefined) {
            const lines = text.split('\n');
            const s = Math.max(1, Number(args.startLine ?? 1));
            const e = Math.min(lines.length, Number(args.endLine ?? lines.length));
            return okJson({ path, startLine: s, endLine: e, content: lines.slice(s - 1, e).join('\n') });
          }
          return okJson({ path, content: text });
        }

        case 'mambo_fs_write_file': {
          const path = normalizeMamboPath(String(args.path ?? ''));
          await this.fs.writeTextFile(path, String(args.content ?? ''));
          return okJson({ ok: true, path });
        }

        case 'mambo_fs_edit_file': {
          const res = await this.fs.editTextFile(
            String(args.path ?? ''),
            String(args.oldText ?? ''),
            String(args.newText ?? ''),
            Boolean(args.replaceAll)
          );
          return okJson({ ok: true, ...res });
        }

        case 'mambo_fs_move_or_delete': {
          const path = normalizeMamboPath(String(args.path ?? ''));
          if (args.action === 'move') {
            const target = normalizeMamboPath(String(args.targetPath ?? ''));
            if (!target) return errJson('targetPath is required for move');
            await this.fs.rename(this.fs.toUri(path), this.fs.toUri(target), { overwrite: true });
            return okJson({ ok: true, action: 'move', from: path, to: target });
          }
          await this.fs.delete(this.fs.toUri(path), { recursive: Boolean(args.recursive) });
          return okJson({ ok: true, action: 'delete', path });
        }

        case 'mambo_fs_search':
          return okJson({
            matches: this.fs.searchFiles(String(args.pattern ?? ''), {
              isRegex: Boolean(args.isRegex),
              caseSensitive: Boolean(args.caseSensitive),
              pathPrefix: typeof args.pathPrefix === 'string' ? args.pathPrefix : undefined,
              maxResults: args.maxResults !== undefined ? Number(args.maxResults) : undefined,
            }),
          });

        case 'mambo_fs_export_patch':
          return okJson({
            patch: this.fs.exportUnifiedDiff(
              Array.isArray(args.paths) ? args.paths.map(String) : undefined
            ),
          });

        case 'mambo_fs_apply_patch':
          return okJson(await this.fs.applyUnifiedDiff(String(args.patch ?? '')));

        // 域 2: 编辑器与诊断
        case 'mambo_editor_get_context': {
          const editor = vscode.window.activeTextEditor;
          return okJson({
            activeFile: editor ? normalizeMamboPath(editor.document.uri.path) : null,
            cursor: editor
              ? { line: editor.selection.active.line + 1, column: editor.selection.active.character + 1 }
              : null,
            selection: editor ? editor.document.getText(editor.selection) : '',
            openDocuments: vscode.workspace.textDocuments.map((d) => d.uri.toString()),
          });
        }

        case 'mambo_editor_open_location': {
          const path = normalizeMamboPath(String(args.path ?? ''));
          const doc = await vscode.workspace.openTextDocument(this.fs.toUri(path));
          const line = Math.max(0, Number(args.line ?? 1) - 1);
          const col = Math.max(0, Number(args.column ?? 1) - 1);
          const pos = new vscode.Position(line, col);
          await vscode.window.showTextDocument(doc, { selection: new vscode.Range(pos, pos) });
          return okJson({ ok: true, path, line: line + 1, column: col + 1 });
        }

        case 'mambo_editor_get_diagnostics': {
          const filter = typeof args.path === 'string' ? normalizeMamboPath(args.path) : null;
          const entries = vscode.languages.getDiagnostics();
          const out: Array<Record<string, unknown>> = [];
          for (const [uri, diags] of entries) {
            const rel = normalizeMamboPath(uri.path);
            if (filter && rel !== filter) continue;
            for (const d of diags) {
              out.push({
                path: rel,
                line: d.range.start.line + 1,
                column: d.range.start.character + 1,
                severity: d.severity,
                source: d.source,
                message: d.message,
              });
            }
          }
          return okJson({ diagnostics: out, indexedCollection: this.indexer.getDiagnosticCollection().name });
        }

        // 域 3: 构建与终端
        case 'mambo_list_targets':
          return okJson({
            boards: Object.values(SUPPORTED_BOARDS),
            runners: ['stlink', 'cmsis-dap'],
            apps: this.fs.listApps(),
            defaults: this.getDefaults(),
          });

        case 'mambo_west_build': {
          const defaults = this.getDefaults();
          const app = normalizeMamboPath(String(args.app ?? defaults.app));
          const board = (args.board ?? defaults.board) as SupportedBoardId;
          const parts = ['west', 'build', '-b', board];
          if (args.pristine) parts.push('--pristine');
          if (args.debug) parts.push('--debug');
          const optLevel =
            args.optLevel === 'default' ||
            args.optLevel === 'Og' ||
            args.optLevel === 'O0' ||
            args.optLevel === 'O2' ||
            args.optLevel === 'Os'
              ? args.optLevel
              : defaults.optLevel;
          if (optLevel && optLevel !== 'default') {
            parts.push('--opt', optLevel);
            const optAll = typeof args.optAll === 'boolean' ? args.optAll : Boolean(defaults.optAll);
            if (optAll) parts.push('--opt-all');
          }
          if (args.tracing) parts.push('--tracing');
          if (args.verbose) parts.push('-v');
          if (typeof args.extraOverlay === 'string' && args.extraOverlay.trim()) {
            parts.push('--extra-dtc-overlay', args.extraOverlay.trim());
          }
          if (typeof args.extraConf === 'string' && args.extraConf.trim()) {
            parts.push('--extra-conf', args.extraConf.trim());
          }
          parts.push(app);
          const termRes = await this.terminal.runCommand(parts.join(' '), true);
          const rawBuild = this.terminal.getLastBuild();
          const lastBuild = rawBuild
            ? {
                success: rawBuild.success,
                board: rawBuild.board,
                app: rawBuild.app,
                elfPath: rawBuild.elfPath,
                binPath: rawBuild.binPath,
                elfSizeBytes: rawBuild.elfBytes?.byteLength ?? 0,
                binSizeBytes: rawBuild.binBytes?.byteLength ?? 0,
                durationMs: rawBuild.durationMs,
                flashUsedBytes: rawBuild.flashUsedBytes,
                flashTotalBytes: rawBuild.flashTotalBytes,
                sramUsedBytes: rawBuild.sramUsedBytes,
                sramTotalBytes: rawBuild.sramTotalBytes,
                diagnostics: rawBuild.diagnostics,
              }
            : null;
          return okJson({
            exitCode: termRes.exitCode,
            command: termRes.command,
            lastBuild,
            output: termRes.output,
          });
        }

        case 'mambo_terminal_run': {
          const cmd = String(args.command ?? '').trim();
          if (!cmd) return errJson('command is required');
          return okJson(await this.terminal.runCommand(cmd, true));
        }

        // 域 4: 硬件与符号
        case 'mambo_hw_status':
          return okJson(await this.arbiter.getStatus());

        case 'mambo_west_flash': {
          const defaults = this.getDefaults();
          const board = (args.board ?? defaults.board) as SupportedBoardId;
          const runner = (args.runner ?? defaults.runner) as FlashRunnerId;
          const rawSpeed =
            typeof args.swdSpeedKhz === 'number' && Number.isFinite(args.swdSpeedKhz)
              ? Math.round(args.swdSpeedKhz)
              : (defaults.swdSpeedKhz ?? 0);
          const verify = typeof args.verify === 'boolean' ? args.verify : (defaults.flashVerify ?? true);
          const reset = typeof args.reset === 'boolean' ? args.reset : (defaults.flashReset ?? true);
          const lastBuild = this.terminal.getLastBuild();
          const res = await this.arbiter.flashAtomic({
            board,
            runner,
            binBytes: lastBuild?.binBytes,
            elfBytes: lastBuild?.elfBytes,
            elfFileName: 'zephyr.elf',
            swdSpeedKhz: rawSpeed > 0 ? rawSpeed : undefined,
            verify,
            reset,
            initiator: 'agent',
          });
          return res.success ? okJson(res) : errJson(res.message, res);
        }

        case 'mambo_hw_control': {
          const action = String(args.action ?? '');
          if (action !== 'reset' && action !== 'halt' && action !== 'resume') {
            return errJson('action must be one of reset, halt, resume');
          }
          const runner = ((args.runner as string | undefined) ?? this.getDefaults().runner) as FlashRunnerId;
          const gate = await this.arbiter.enforceSafetyGate(
            2,
            `hw_control(${action}, runner=${runner})`,
            'agent',
            Boolean(args.powerDisconnectedConfirmed)
          );
          if (!gate.allowed) return errJson(gate.reason ?? 'Blocked by Level 2 safety gate');
          const core = this.getCoreAdapter();
          if (!core?.controlTarget) {
            return errJson('Hardware control adapter unavailable');
          }
          await core.controlTarget(action, runner);
          return okJson({ ok: true, action, runner });
        }

        case 'mambo_elf_query_symbols': {
          const core = this.getCoreAdapter();
          const elf = this.terminal.getLastBuild()?.elfBytes;
          if (!core?.queryElfSymbols || !elf) {
            return okJson({
              symbols: [],
              note: 'No built zephyr.elf available in current session.',
            });
          }
          const syms = await core.queryElfSymbols(
            elf,
            typeof args.filter === 'string' ? args.filter : undefined
          );
          const limit = Number(args.limit ?? 100);
          return okJson({ total: syms.length, symbols: syms.slice(0, limit) });
        }

        case 'mambo_swd_access_symbol': {
          const mode = args.mode === 'write' ? 'write' : 'read';
          const core = this.getCoreAdapter();
          const runner = ((args.runner as string | undefined) ?? this.getDefaults().runner) as FlashRunnerId;
          const address = Number(args.address);
          const size = Number(args.size);
          if (mode === 'write') {
            const gate = await this.arbiter.enforceSafetyGate(
              2,
              `swd_write(0x${address.toString(16)})`,
              'agent',
              Boolean(args.powerDisconnectedConfirmed)
            );
            if (!gate.allowed) return errJson(gate.reason ?? 'Blocked by Level 2 safety gate');
            if (!core?.writeSwdSymbol) {
              return errJson('SWD write adapter unavailable');
            }
            const value = args.value as number | string;
            return okJson({ ok: true, result: await core.writeSwdSymbol(address, value, args.type as string | undefined, runner) });
          }
          if (!core?.readSwdSymbol) {
            return errJson('SWD read adapter unavailable');
          }
          return okJson({ ok: true, value: await core.readSwdSymbol(address, size, args.type as string | undefined, runner) });
        }

        case 'mambo_target_io': {
          const action = args.action === 'write' ? 'write' : 'read';
          const core = this.getCoreAdapter();
          if (action === 'write') {
            const gate = await this.arbiter.enforceSafetyGate(
              2,
              'target_io write',
              'agent',
              Boolean(args.powerDisconnectedConfirmed)
            );
            if (!gate.allowed) return errJson(gate.reason ?? 'Blocked by Level 2 safety gate');
          }
          const elfBytes =
            this.terminal.getLastBuild()?.elfBytes ??
            (this.fs.hasFile('build/zephyr/zephyr.elf')
              ? this.fs.readBinaryFile('build/zephyr/zephyr.elf')
              : undefined);
          if (!core?.targetIo) {
            if (action === 'read') {
              return okJson({ output: this.terminal.getRecentOutput(40), source: 'terminal-buffer' });
            }
            return errJson('Target RTT IO adapter unavailable');
          }
          return okJson(
            await core.targetIo(
              action,
              typeof args.payload === 'string' ? args.payload : undefined,
              elfBytes
            )
          );
        }

        // 域 5: 示波器跨插件代理 (captainkaz.serial-plotter-vscode)
        case 'mambo_plotter_session': {
          const api = await this.arbiter.ensurePlotterApi();
          if (!api) return errJson('Extension captainkaz.serial-plotter-vscode is not available');
          const action = String(args.action ?? 'status');
          if (action === 'suspend') {
            await api.suspendHardwareProbe();
            return okJson({ ok: true, action: 'suspend' });
          }
          if (action === 'resume') {
            await api.resumeHardwareProbe();
            return okJson({ ok: true, action: 'resume' });
          }
          if (action === 'open') {
            const out = await api.openSession?.({
              mode: (args.mode as 'rtt' | 'serial' | 'swd') ?? 'rtt',
              board: typeof args.board === 'string' ? args.board : this.getDefaults().board,
              baudRate: args.baudRate !== undefined ? Number(args.baudRate) : undefined,
            });
            return okJson({ ok: true, action: 'open', session: out ?? null });
          }
          return okJson({ ok: true, status: (await api.getStatus?.()) ?? null });
        }

        case 'mambo_plotter_configure_math_views': {
          const api = await this.arbiter.ensurePlotterApi();
          if (!api?.configureMathViews) {
            return errJson('serial-plotter-vscode configureMathViews API not available');
          }
          const out = await api.configureMathViews((args.config as Record<string, unknown>) ?? {});
          return okJson({ ok: true, result: out ?? null });
        }

        case 'mambo_plotter_get_channel_stats': {
          const api = await this.arbiter.ensurePlotterApi();
          if (!api?.getChannelStats) {
            return errJson('serial-plotter-vscode getChannelStats API not available');
          }
          const channels = Array.isArray(args.channels) ? args.channels.map(String) : undefined;
          return okJson({ stats: await api.getChannelStats(channels) });
        }

        case 'mambo_plotter_get_fft_report': {
          const api = await this.arbiter.ensurePlotterApi();
          if (!api?.getFftReport) {
            return errJson('serial-plotter-vscode getFftReport API not available');
          }
          return okJson({
            report: await api.getFftReport(
              String(args.channel ?? ''),
              (args.options as Record<string, unknown>) ?? undefined
            ),
          });
        }

        // 域 6: 诊断与协作
        case 'mambo_diagnose_fault': {
          const defaults = this.getDefaults();
          const runner = ((args.runner as string | undefined) ?? defaults.runner) as FlashRunnerId;
          const swdSpeedKhz =
            defaults.swdSpeedKhz && defaults.swdSpeedKhz > 0 ? defaults.swdSpeedKhz : undefined;
          return okJson(await this.terminal.runFaultDump(runner, swdSpeedKhz));
        }

        case 'mambo_trace_capture': {
          if (!this.traceHost) {
            return errJson('Perfetto Trace 视图宿主尚未就绪');
          }
          const rawApp = typeof args.app === 'string' ? normalizeMamboPath(args.app) : '';
          if (!rawApp) {
            return errJson('mambo_trace_capture 需要显式提供 app 参数，绝不自动推断目标应用。');
          }
          const rawMode = typeof args.mode === 'string' ? args.mode : 'swd-kernel';
          const mode: 'swd-kernel' | 'mambo-ring' | 'sysview-rtt' =
            rawMode === 'mambo-ring' || rawMode === 'sysview-rtt' ? rawMode : 'swd-kernel';
          const durationMs =
            typeof args.durationMs === 'number' && Number.isFinite(args.durationMs)
              ? Math.max(500, Math.min(30000, Math.round(args.durationMs)))
              : 3000;
          const watchSymbols = Array.isArray(args.watchSymbols)
            ? args.watchSymbols.map((s) => String(s).trim()).filter(Boolean)
            : undefined;
          await this.traceHost.openPanel({ mode, app: rawApp });
          const res = await this.traceHost.startCapture({
            mode,
            app: rawApp,
            durationMs,
            watchSymbols,
          });
          if (!res) {
            return errJson('Perfetto 追踪采集未返回结果（可能被用户取消或目标 App 尚未构建 ELF）');
          }
          const { pftrace: _omitBinary, ...summary } = res;
          return okJson({
            ...summary,
            pftraceBytes: res.pftrace instanceof Uint8Array ? res.pftrace.byteLength : 0,
          });
        }

        case 'mambo_run_precommit':
          return okJson(await this.terminal.runPrecommit(Boolean(args.allFiles)));

        case 'mambo_git_create_pr': {
          const res = await this.terminal.createGitHubPr({
            repo: typeof args.repo === 'string' ? args.repo : undefined,
            base: typeof args.base === 'string' ? args.base : undefined,
            branch: typeof args.branch === 'string' ? args.branch : undefined,
            title: String(args.title ?? ''),
            body: String(args.body ?? ''),
          });
          return res.ok ? okJson(res) : errJson(res.message, res);
        }

        // 扩展能力: LSP / 构建与引脚分析 / Kconfig / Live Watch / 探针与复现包 (7)
        case 'mambo_lsp_query': {
          if (!this.routerOptions.queryLsp) {
            return failJson({
              ok: false,
              error: 'LSP 查询回调 (queryLsp) 尚未配置，请确认扩展已初始化。',
            });
          }
          return wrapHandlerResult(await this.routerOptions.queryLsp(args ?? {}));
        }

        case 'mambo_build_analyze': {
          if (!this.routerOptions.analyzeBuild) {
            return failJson({
              ok: false,
              error: '构建内存分析回调 (analyzeBuild) 尚未配置，请确认扩展已初始化。',
            });
          }
          return wrapHandlerResult(await this.routerOptions.analyzeBuild(args ?? {}));
        }

        case 'mambo_dts_pinout': {
          if (!this.routerOptions.analyzePinout) {
            return failJson({
              ok: false,
              error: 'DeviceTree 引脚分析回调 (analyzePinout) 尚未配置，请确认扩展已初始化。',
            });
          }
          return wrapHandlerResult(await this.routerOptions.analyzePinout(args ?? {}));
        }

        case 'mambo_kconfig_edit': {
          if (!this.routerOptions.editKconfig) {
            return failJson({
              ok: false,
              error: 'Kconfig 编辑回调 (editKconfig) 尚未配置，请确认扩展已初始化。',
            });
          }
          return wrapHandlerResult(await this.routerOptions.editKconfig(args ?? {}));
        }

        case 'mambo_live_watch': {
          const params = args ?? {};
          const action = String(params.action ?? '').trim().toLowerCase();
          if (action === 'write') {
            const gate = await this.arbiter.enforceSafetyGate(
              2,
              '通过 Live Watch 在线写入 MCU SRAM 变量',
              'agent',
              Boolean(params.powerDisconnectedConfirmed)
            );
            if (!gate.allowed) {
              return failJson({
                ok: false,
                blocked: true,
                error: gate.reason ?? '用户未通过 Level 2 物理安全确认门禁。',
              });
            }
          }
          if (!this.routerOptions.liveWatchAction) {
            return failJson({
              ok: false,
              error: 'Live Watch 回调 (liveWatchAction) 尚未配置，请确认扩展已初始化。',
            });
          }
          return wrapHandlerResult(await this.routerOptions.liveWatchAction(params, 'agent'));
        }

        case 'mambo_probe_manage': {
          if (!this.routerOptions.manageProbes) {
            return failJson({
              ok: false,
              error: '调试探针管理回调 (manageProbes) 尚未配置，请确认扩展已初始化。',
            });
          }
          return wrapHandlerResult(await this.routerOptions.manageProbes(args ?? {}));
        }

        case 'mambo_repro_bundle': {
          if (!this.routerOptions.reproBundleAction) {
            return failJson({
              ok: false,
              error: '复现现场分享包回调 (reproBundleAction) 尚未配置，请确认扩展已初始化。',
            });
          }
          return wrapHandlerResult(await this.routerOptions.reproBundleAction(args ?? {}));
        }

        default:
          return errJson(`Unhandled MCP tool: ${name}`);
      }
    } catch (err) {
      return errJson(err instanceof Error ? err.message : String(err));
    }
  }
}
