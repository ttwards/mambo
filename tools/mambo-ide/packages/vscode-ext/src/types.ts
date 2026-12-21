// SPDX-License-Identifier: Apache-2.0

export type SupportedBoardId = 'robomaster_board_c' | 'dm_mc02' | 'robomaster_board_a';

export type FlashRunnerId = 'stlink' | 'cmsis-dap' | 'dfu';

export type BuildOptLevel = 'default' | 'Og' | 'O0' | 'O2' | 'Os';

export type HardwareAuthMode = 'prompt' | 'session_trust';

export type SafetyLevel = 0 | 1 | 2;

export interface DeepLinkParams {
  app?: string;
  board?: SupportedBoardId;
  repo?: string;
  ref?: string;
  repro?: string;
}

export interface BuildOptions {
  app: string;
  board: SupportedBoardId;
  pristine?: boolean;
  debug?: boolean;
  optLevel?: BuildOptLevel;
  optAll?: boolean;
  verbose?: boolean;
  tracing?: boolean;
  dryRun?: boolean;
  extraOverlay?: string;
  extraConf?: string;
  externalRepoInfo?: { repo: string; ref?: string; mountPrefix?: string };
  onLog?: (line: string) => void;
}

export interface SdkMetadataSnapshot {
  board: SupportedBoardId;
  fullName?: string;
  mcu?: string;
  mamboCommit?: string | null;
  zephyrCommit?: string | null;
  tier1Archives: string[];
  sourceCount: number;
  pythonFileCount: number;
  prewarmedObjectCount: number;
  linkerScript: string;
  linkerFlags: string[];
  baselineConfig?: {
    dotConfig: string;
    zephyrDts: string;
    autoconfH: string;
    devicetreeGeneratedH: string;
  };
}

export interface BuildArtifactResult {
  success: boolean;
  board: SupportedBoardId;
  app: string;
  elfBytes?: Uint8Array;
  binBytes?: Uint8Array;
  elfPath?: string;
  binPath?: string;
  durationMs: number;
  flashUsedBytes?: number;
  flashTotalBytes?: number;
  sramUsedBytes?: number;
  sramTotalBytes?: number;
  diagnostics: Array<{
    file: string;
    line: number;
    column: number;
    severity: 'error' | 'warning' | 'info';
    message: string;
    stage?: string;
    notes?: Array<{
      file: string;
      line: number;
      column: number;
      message: string;
    }>;
  }>;
  stdout: string;
}

export interface FlashResult {
  success: boolean;
  runner: FlashRunnerId;
  board: SupportedBoardId;
  bytesWritten: number;
  verified: boolean;
  resetIssued: boolean;
  durationMs: number;
  message: string;
  troubleshooting?: string[];
}

export interface ElfSymbolEntry {
  name: string;
  address: number;
  addressHex: string;
  size: number;
  section: string;
  type?: 'function' | 'object' | 'other';
}

export interface TargetFaultSnapshot {
  cfsr?: number;
  hfsr?: number;
  dfsr?: number;
  afsr?: number;
  mmfar?: number;
  bfar?: number;
  pc?: number;
  lr?: number;
  sp?: number;
  psr?: number;
  source: 'swd' | 'rtt-log' | 'mock';
  rawText?: string;
}

export interface SerialPlotterExtensionApi {
  openWorkbench?(opts: { viewColumn: 'beside'; autoConnectRtt: boolean }): Promise<void>;
  ingestExternalStream?(chunk: Uint8Array, timestampMs: number): void;
  suspendHardwareProbe(): Promise<void>;
  resumeHardwareProbe(): Promise<void>;
  loadElf(elfBytes: Uint8Array, fileName?: string): Promise<void>;
  openSession?(options?: { mode?: 'rtt' | 'serial' | 'swd'; board?: string; baudRate?: number }): Promise<unknown>;
  configureMathViews?(config: Record<string, unknown>): Promise<unknown>;
  getChannelStats?(channels?: string[]): Promise<unknown>;
  getFftReport?(channel: string, options?: Record<string, unknown>): Promise<unknown>;
  getStatus?(): Promise<{
    connected: boolean;
    hardwareConnected?: boolean;
    openedProbeCount?: number;
    mode?: string;
    probeLocked?: boolean;
    elfLoaded?: string;
  }>;
}

export interface RtosThreadSnapshot {
  readonly tid: number;
  readonly addr: number;
  readonly name: string;
  readonly state: string;
  readonly priority: number;
  readonly isCurrent: boolean;
  readonly stackStart: number;
  readonly stackSize: number;
  readonly stackUsed: number;
  readonly stackPeakUsed?: number;
  readonly sp?: number;
  readonly pc?: number;
  readonly entrySymbol?: string;
}

export interface MamboCoreAdapter {
  buildFirmware?(options: BuildOptions, fsFiles: Map<string, string>): Promise<BuildArtifactResult>;
  flashFirmware?(options: {
    board: SupportedBoardId;
    runner: FlashRunnerId;
    binBytes?: Uint8Array;
    elfBytes?: Uint8Array;
    swdSpeedKhz?: number;
    verify?: boolean;
    reset?: boolean;
    onProgress?: (line: string) => void;
  }): Promise<FlashResult>;
  syntaxCheckFile?(filePath: string, content: string, board: SupportedBoardId): Promise<
    Array<{
      file: string;
      line: number;
      column: number;
      severity: 'error' | 'warning' | 'info';
      message: string;
    }>
  >;
  queryElfSymbols?(elfBytes: Uint8Array, filter?: string): Promise<ElfSymbolEntry[]>;
  runBinutil?(
    tool: string,
    args: string[],
    extraFiles?: Record<string, Uint8Array>
  ): Promise<{
    exitCode: number;
    stdout: string;
    stderr: string;
    outputFiles: Record<string, Uint8Array>;
  }>;
  readSwdSymbol?(address: number, size: number, type?: string, runner?: FlashRunnerId): Promise<unknown>;
  writeSwdSymbol?(address: number, value: number | string, type?: string, runner?: FlashRunnerId): Promise<unknown>;
  readFaultRegisters?(runner?: FlashRunnerId, swdSpeedKhz?: number): Promise<TargetFaultSnapshot>;
  controlTarget?(action: 'reset' | 'halt' | 'resume', runner?: FlashRunnerId): Promise<void>;
  targetIo?(action: 'read' | 'write', payload?: string, elfBytes?: Uint8Array): Promise<{ output: string }>;
  getSdkMetadata?(board: SupportedBoardId): Promise<SdkMetadataSnapshot>;
  hasGdbJspi?(): boolean;
  loadSvdText?(board: SupportedBoardId): Promise<string | null>;
  resolveExternalSource?(
    board: SupportedBoardId,
    rawPath: string
  ): Promise<{ content: string; origin?: string; mimeType?: string } | null>;
  readSwdBlock?(address: number, length: number, runner?: FlashRunnerId): Promise<Uint8Array | null>;
  openGdbRspSession?(opts: {
    board: SupportedBoardId;
    runner: FlashRunnerId;
    swdSpeedKhz?: number;
    elfBytes?: Uint8Array;
    onReply: (bytes: Uint8Array) => void;
    onLog?: (msg: string) => void;
  }): Promise<{
    feedBytes(bytes: Uint8Array): void;
    readTargetMemory(addr: number, length: number): Promise<Uint8Array>;
    writeTargetU32(addr: number, value: number): Promise<void>;
    listRtosThreads?(forceRefresh?: boolean): Promise<readonly RtosThreadSnapshot[]>;
    dispose(): Promise<void>;
  }>;
  startGdbSession?(opts: {
    files: Record<string, Uint8Array>;
    args: string[];
    onStdout: (text: string) => void;
    onStderr: (text: string) => void;
    onRemote: (bytes: Uint8Array) => void;
    onProgress?: (msg: string) => void;
  }): Promise<{
    stdin(text: string): void;
    remote(bytes: Uint8Array): void;
    exited: Promise<unknown>;
    terminate?(): void;
  }>;
  openSwdTraceTransport?(
    runner: FlashRunnerId,
    board: SupportedBoardId,
    swdSpeedKhz?: number
  ): Promise<import('../../core/src/swd-profiler.ts').SwdTraceTransport>;
  getSdkTraceMetadata?(
    board: SupportedBoardId,
    tracing?: boolean
  ): Promise<{ dotConfig?: string; offsetsH?: string; cpuFreqHz?: number }>;
  hasTracingSdk?(board: SupportedBoardId): Promise<boolean>;
  clearAssetCache?(): Promise<{ cacheDeleted: boolean; idbDeleted: boolean }>;
  getSdkOverlayBundle?(board: SupportedBoardId): Promise<{
    sdkFiles: Record<string, string | Uint8Array>;
    zephyrCommit?: string;
    includeDirs: string[];
    defines: string[];
  }>;
  loadClangFormatWasmBytes?(): Promise<Uint8Array | null>;
  loadTreeSitterAssets?(): Promise<{
    jsUrl: string;
    coreWasmBytes: Uint8Array;
    cWasmBytes: Uint8Array;
  } | null>;
  setPreferredProbeSerial?(kind: 'stlink' | 'cmsis-dap', serial?: string): void;
  getPreferredProbeSerial?(kind: 'stlink' | 'cmsis-dap'): string | undefined;
  listConnectedProbes?(): Promise<
    Array<{
      kind: 'stlink' | 'cmsis-dap';
      vendorId: number;
      productId: number;
      serialNumber?: string;
      productName?: string;
      index?: number;
    }>
  >;
  inspectCrash?(
    runner: FlashRunnerId,
    board: SupportedBoardId,
    swdSpeedKhz?: number
  ): Promise<import('../../core/src/crash-inspector.ts').CrashInspectionReport>;
  releaseAllProbes?(): Promise<{
    closedDrivers: number;
    hostClosedHidSessions: number;
    hostClosedUsb: number;
    hostClosedHid: number;
    hostRemainingOpened: number;
  }>;
  loadStm32PackageIndex?(): Promise<unknown | null>;
  regenerateConfigWithPyodide?(
    board: SupportedBoardId,
    app: string,
    prjConfText: string,
    overlayText: string,
    runPython?: (code: string) => Promise<{ stdout: string; stderr: string; exitCode: number }>
  ): Promise<{
    engine: 'pyodide-real' | 'deterministic-fallback';
    durationMs: number;
    warnings: string[];
    dotConfig: string;
    autoconfH: string;
    zephyrDts: string;
    devicetreeGeneratedH: string;
  }>;
}

export interface BoardMetadata {
  id: SupportedBoardId;
  displayName: string;
  mcu: string;
  flashBytes: number;
  sramBytes: number;
  defaultRunner: FlashRunnerId;
}

export const SUPPORTED_BOARDS: Record<SupportedBoardId, BoardMetadata> = {
  robomaster_board_c: {
    id: 'robomaster_board_c',
    displayName: 'DJI RoboMaster Board C (STM32F407IG)',
    mcu: 'STM32F407IGH6',
    flashBytes: 1024 * 1024,
    sramBytes: 128 * 1024,
    defaultRunner: 'stlink',
  },
  dm_mc02: {
    id: 'dm_mc02',
    displayName: 'Damiao DM-MC02 (STM32H723VG)',
    mcu: 'STM32H723VGT6',
    flashBytes: 1024 * 1024,
    sramBytes: 320 * 1024,
    defaultRunner: 'cmsis-dap',
  },
  robomaster_board_a: {
    id: 'robomaster_board_a',
    displayName: 'DJI RoboMaster Board A (STM32F427II)',
    mcu: 'STM32F427IIH6',
    flashBytes: 2048 * 1024,
    sramBytes: 192 * 1024,
    defaultRunner: 'stlink',
  },
};

export interface SidebarBuildState {
  app: string;
  board: SupportedBoardId;
  runner: FlashRunnerId;
  swdSpeedKhz: number;
  flashVerify: boolean;
  flashReset: boolean;
  optLevel: BuildOptLevel;
  optAll: boolean;
  pristine: boolean;
  debug: boolean;
  verbose: boolean;
  tracing: boolean;
  extraOverlay: string;
  extraConf: string;
  authMode: HardwareAuthMode;
  apps: string[];
  workspaceMode: 'memory' | 'indexeddb' | 'local-folder';
  dirtyCount: number;
  mountedRepos?: Array<{ repo: string; ref: string; mountPrefix: string }>;
  activeProbeId?: string;
  activeProbeLabel?: string;
  probeHolder?: string;
  probeBusy?: boolean;
  offlineReady?: boolean;
  sdkOverrideCount?: number;
  githubLogin?: string;
  githubAuthSource?: 'pat' | 'vscode-oauth';
}
