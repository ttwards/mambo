// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import {
  CAstLspEngine,
  ClangFormatEngine,
  type CAssistSymbolKind,
  type ClangFormatEngineKind,
  type ClangFormatResult,
  type InactiveMacroRange,
  type LspCompletionItem,
  type LspDocumentSymbol,
  type LspHoverResult,
  type LspLocation,
  type LspReference,
  type LspSignatureHelp,
  type LspWorkspaceSymbol,
  type OverlayDecoration,
  type TreeSitterRuntimeLike,
} from '../../core/src/index.ts';
import {
  MAMBO_FS_SCHEME,
  MamboFsProvider,
  isSdkOverlayPath,
  normalizeMamboPath,
} from './mambo-fs-provider';
import type { MamboCoreAdapter, SupportedBoardId } from './types';

export interface IndexedSymbol {
  name: string;
  kind: 'macro' | 'function' | 'type' | 'enum';
  file: string;
  line: number;
  signature: string;
  doc?: string;
}

export type MamboLspQueryAction =
  | 'definition'
  | 'declaration'
  | 'implementation'
  | 'hover'
  | 'completion'
  | 'signature'
  | 'documentSymbols'
  | 'workspaceSymbols'
  | 'references'
  | 'activeMacros'
  | 'format';

export interface MamboLspQueryRequest {
  action: MamboLspQueryAction | string;
  path?: string;
  /** 默认 0-based（与 LSP 对齐）；若 `oneBased: true` 则自动减 1 */
  line?: number;
  /** 默认 0-based（兼容 `column` 别名） */
  col?: number;
  column?: number;
  oneBased?: boolean;
  query?: string;
  content?: string;
  limit?: number;
}

export interface MamboLspQueryResult {
  action: MamboLspQueryAction;
  path?: string;
  locations?: LspLocation[];
  hover?: LspHoverResult | null;
  items?: LspCompletionItem[];
  signatureHelp?: LspSignatureHelp | null;
  documentSymbols?: LspDocumentSymbol[];
  workspaceSymbols?: LspWorkspaceSymbol[];
  references?: LspReference[];
  activeMacros?: {
    macros: Record<string, string>;
    inactiveRanges: InactiveMacroRange[];
  };
  format?: ClangFormatResult;
}

export interface DocumentFormatResult {
  formatted: string;
  changed: boolean;
  engine: ClangFormatEngineKind;
  warnings: string[];
  edits: vscode.TextEdit[];
}

export interface BuildOutputsRefreshReport {
  compileCommandsLoaded: boolean;
  kconfigCount: number;
  dtsLabelCount: number;
  dtsAliasCount: number;
  overlayIndexedFiles: number;
}

const INDEX_PREFIXES = [
  'apps/',
  'samples/',
  'template/',
  'drivers/',
  'include/',
  'lib/',
  'src/',
  'build/zephyr/include/generated/zephyr/autoconf.h',
  'build/zephyr/include/generated/zephyr/devicetree_generated.h',
];

const MAX_OVERLAY_INDEX_FILES = 1200;
const OVERLAY_INDEX_BATCH_SIZE = 40;

const C_LANGUAGE_SELECTOR: vscode.DocumentSelector = [
  { language: 'c' },
  { language: 'cpp' },
  { language: 'devicetree' },
  { scheme: MAMBO_FS_SCHEME, pattern: '**/*.{c,h,cc,cpp,hpp,dts,dtsi,overlay}' },
];

const C_FORMAT_SELECTOR: vscode.DocumentSelector = [
  { language: 'c' },
  { language: 'cpp' },
  { scheme: MAMBO_FS_SCHEME, pattern: '**/*.{c,h,cc,cpp,hpp}' },
];

function createFallbackDiagnosticCollection(name: string): vscode.DiagnosticCollection {
  const map = new Map<string, readonly vscode.Diagnostic[]>();
  return {
    name,
    set(
      first: vscode.Uri | ReadonlyArray<[vscode.Uri, readonly vscode.Diagnostic[] | undefined]>,
      second?: readonly vscode.Diagnostic[]
    ): void {
      if (Array.isArray(first)) {
        for (const [uri, diags] of first) {
          if (diags) map.set(uri.toString(), diags);
          else map.delete(uri.toString());
        }
      } else {
        const uri = first as vscode.Uri;
        if (second) map.set(uri.toString(), second);
        else map.delete(uri.toString());
      }
    },
    delete(uri: vscode.Uri): void {
      map.delete(uri.toString());
    },
    clear(): void {
      map.clear();
    },
    forEach(
      callback: (
        uri: vscode.Uri,
        diagnostics: readonly vscode.Diagnostic[],
        collection: vscode.DiagnosticCollection
      ) => unknown,
      thisArg?: unknown
    ): void {
      for (const [uriStr, diags] of map.entries()) {
        callback.call(thisArg, vscode.Uri.parse(uriStr), diags, this);
      }
    },
    get(uri: vscode.Uri): readonly vscode.Diagnostic[] | undefined {
      return map.get(uri.toString());
    },
    has(uri: vscode.Uri): boolean {
      return map.has(uri.toString());
    },
    dispose(): void {
      map.clear();
    },
    [Symbol.iterator](): Iterator<[vscode.Uri, readonly vscode.Diagnostic[]]> {
      const entries: Array<[vscode.Uri, readonly vscode.Diagnostic[]]> = [];
      for (const [uriStr, diags] of map.entries()) {
        entries.push([vscode.Uri.parse(uriStr), diags]);
      }
      return entries[Symbol.iterator]();
    },
  };
}

function mapCompletionKind(kind: LspCompletionItem['kind']): vscode.CompletionItemKind {
  const K = (vscode as unknown as { CompletionItemKind?: typeof vscode.CompletionItemKind })
    .CompletionItemKind;
  switch (kind) {
    case 'function':
      return K?.Function ?? (2 as vscode.CompletionItemKind);
    case 'struct':
    case 'union':
      return K?.Struct ?? (21 as vscode.CompletionItemKind);
    case 'enum':
      return K?.Enum ?? (12 as vscode.CompletionItemKind);
    case 'enum_member':
      return K?.EnumMember ?? (19 as vscode.CompletionItemKind);
    case 'typedef':
      return K?.Interface ?? (7 as vscode.CompletionItemKind);
    case 'macro':
    case 'kconfig':
    case 'dts_label':
    case 'dts_alias':
      return K?.Constant ?? (20 as vscode.CompletionItemKind);
    case 'field':
      return K?.Field ?? (4 as vscode.CompletionItemKind);
    case 'variable':
      return K?.Variable ?? (5 as vscode.CompletionItemKind);
    case 'header':
      return K?.File ?? (16 as vscode.CompletionItemKind);
    case 'keyword':
      return K?.Keyword ?? (13 as vscode.CompletionItemKind);
    default:
      return K?.Text ?? (0 as vscode.CompletionItemKind);
  }
}

function mapSymbolKind(kind: CAssistSymbolKind): vscode.SymbolKind {
  const S = (vscode as unknown as { SymbolKind?: typeof vscode.SymbolKind }).SymbolKind;
  switch (kind) {
    case 'function':
      return S?.Function ?? (11 as vscode.SymbolKind);
    case 'struct':
    case 'union':
      return S?.Struct ?? (22 as vscode.SymbolKind);
    case 'enum':
      return S?.Enum ?? (9 as vscode.SymbolKind);
    case 'enum_member':
      return S?.EnumMember ?? (21 as vscode.SymbolKind);
    case 'typedef':
      return S?.Interface ?? (10 as vscode.SymbolKind);
    case 'macro':
    case 'kconfig':
    case 'dts_label':
    case 'dts_alias':
      return S?.Constant ?? (13 as vscode.SymbolKind);
    case 'field':
      return S?.Field ?? (7 as vscode.SymbolKind);
    case 'variable':
    default:
      return S?.Variable ?? (12 as vscode.SymbolKind);
  }
}

function scoreOverlayPriority(path: string): number {
  const isHeader = /\.(h|hpp|inl)$/i.test(path);
  let score = isHeader ? 200 : 50;
  if (path.startsWith('sdk/generated/')) score += 400;
  else if (path.startsWith('zephyr/include/zephyr/')) score += 350;
  else if (path.startsWith('zephyr/include/')) score += 300;
  else if (path.startsWith('modules/hal/stm32/')) score += 260;
  else if (path.startsWith('zephyr/kernel/')) score += 220;
  else if (path.startsWith('zephyr/drivers/')) score += 200;
  else if (path.startsWith('zephyr/subsys/')) score += 160;
  else if (path.startsWith('modules/')) score += 120;
  return score;
}

function normalizeLspAction(raw: string): MamboLspQueryAction {
  const key = raw.trim().toLowerCase().replace(/[\s_-]+/g, '');
  switch (key) {
    case 'definition':
    case 'def':
    case 'gotodefinition':
      return 'definition';
    case 'declaration':
    case 'decl':
    case 'gotodeclaration':
      return 'declaration';
    case 'implementation':
    case 'impl':
    case 'gotoimplementation':
      return 'implementation';
    case 'hover':
      return 'hover';
    case 'completion':
    case 'completions':
    case 'complete':
      return 'completion';
    case 'signature':
    case 'signaturehelp':
      return 'signature';
    case 'documentsymbol':
    case 'documentsymbols':
    case 'symbols':
    case 'outline':
      return 'documentSymbols';
    case 'workspacesymbol':
    case 'workspacesymbols':
    case 'search':
      return 'workspaceSymbols';
    case 'reference':
    case 'references':
    case 'findreferences':
      return 'references';
    case 'activemacros':
    case 'macros':
      return 'activeMacros';
    case 'format':
    case 'clangformat':
      return 'format';
    default:
      throw new Error(`不支持的 LSP 查询动作: "${raw}"`);
  }
}

/**
 * C / Zephyr / DeviceTree 完整 LSP 索引器、`.clang-format` 格式化器、
 * 只读 SDK 教学角标提供者与保存时 Wasm `-fsyntax-only` 诊断回传。
 */
export class CSymbolIndexer
  implements
    vscode.DefinitionProvider,
    vscode.DeclarationProvider,
    vscode.ImplementationProvider,
    vscode.HoverProvider,
    vscode.CompletionItemProvider,
    vscode.SignatureHelpProvider,
    vscode.DocumentSymbolProvider,
    vscode.WorkspaceSymbolProvider,
    vscode.ReferenceProvider,
    vscode.DocumentFormattingEditProvider,
    vscode.FileDecorationProvider,
    vscode.Disposable
{
  private readonly diagnostics: vscode.DiagnosticCollection;
  private readonly symbols = new Map<string, IndexedSymbol[]>();
  private readonly lspEngine = new CAstLspEngine();
  private readonly formatEngine = new ClangFormatEngine();
  private readonly disposables: vscode.Disposable[] = [];
  private readonly registeredContexts = new WeakSet<object>();
  private readonly _onDidChangeFileDecorations: vscode.EventEmitter<
    vscode.Uri | vscode.Uri[] | undefined
  >;
  readonly onDidChangeFileDecorations: vscode.Event<vscode.Uri | vscode.Uri[] | undefined>;

  private providersRegistered = false;
  private overlayIndexGeneration = 0;
  private overlayIndexPromise: Promise<number> = Promise.resolve(0);

  constructor(
    private readonly fs: MamboFsProvider,
    private readonly getCoreAdapter: () => MamboCoreAdapter | undefined,
    private readonly getBoard: () => SupportedBoardId
  ) {
    this.diagnostics =
      typeof vscode.languages?.createDiagnosticCollection === 'function'
        ? vscode.languages.createDiagnosticCollection('mambo-c')
        : createFallbackDiagnosticCollection('mambo-c');

    this._onDidChangeFileDecorations = new vscode.EventEmitter<
      vscode.Uri | vscode.Uri[] | undefined
    >();
    this.onDidChangeFileDecorations = this._onDidChangeFileDecorations.event;

    this.disposables.push(this.diagnostics, this._onDidChangeFileDecorations);

    if (typeof vscode.workspace?.onDidSaveTextDocument === 'function') {
      this.disposables.push(
        vscode.workspace.onDidSaveTextDocument((doc) => {
          void this.handleDocumentSave(doc);
        })
      );
    }

    if (typeof this.fs.onDidChangeOverlayDecorations === 'function') {
      this.disposables.push(
        this.fs.onDidChangeOverlayDecorations(() => {
          // 传入 undefined 触发全量轻量重绘，避免工作区带 /mambo 前缀 URI 与内部规范路径不一致导致角标刷新延迟
          this.refreshDecorations(undefined);
        })
      );
    }

    // 保持与未显式调用 `register(context)` 的现有调用方完全向后兼容（内部幂等去重）
    this.registerProviders();
  }

  /**
   * 一次性注册全部 11 个 VS Code Provider（含 9 个语言服务 + 格式化 + 文件教学角标）。
   * 仅在宿主提供对应 `register*` API 时注册，确保精简 Mock 测试环境零崩溃，且多次调用幂等不重复注册。
   */
  register(context?: vscode.ExtensionContext): vscode.Disposable {
    this.registerProviders();
    if (context && Array.isArray(context.subscriptions) && !this.registeredContexts.has(context)) {
      this.registeredContexts.add(context);
      context.subscriptions.push(this);
    }
    return this;
  }

  private registerProviders(): void {
    if (this.providersRegistered) return;
    this.providersRegistered = true;

    const langs = vscode.languages as unknown as Partial<typeof vscode.languages> | undefined;
    const win = vscode.window as unknown as Partial<typeof vscode.window> | undefined;

    if (typeof langs?.registerDefinitionProvider === 'function') {
      this.disposables.push(langs.registerDefinitionProvider(C_LANGUAGE_SELECTOR, this));
    }
    if (typeof langs?.registerDeclarationProvider === 'function') {
      this.disposables.push(langs.registerDeclarationProvider(C_LANGUAGE_SELECTOR, this));
    }
    if (typeof langs?.registerImplementationProvider === 'function') {
      this.disposables.push(langs.registerImplementationProvider(C_LANGUAGE_SELECTOR, this));
    }
    if (typeof langs?.registerHoverProvider === 'function') {
      this.disposables.push(langs.registerHoverProvider(C_LANGUAGE_SELECTOR, this));
    }
    if (typeof langs?.registerCompletionItemProvider === 'function') {
      this.disposables.push(
        langs.registerCompletionItemProvider(C_LANGUAGE_SELECTOR, this, '.', '>', '/', '<', '_')
      );
    }
    if (typeof langs?.registerSignatureHelpProvider === 'function') {
      this.disposables.push(
        langs.registerSignatureHelpProvider(C_LANGUAGE_SELECTOR, this, '(', ',')
      );
    }
    if (typeof langs?.registerDocumentSymbolProvider === 'function') {
      this.disposables.push(langs.registerDocumentSymbolProvider(C_LANGUAGE_SELECTOR, this));
    }
    if (typeof langs?.registerWorkspaceSymbolProvider === 'function') {
      this.disposables.push(langs.registerWorkspaceSymbolProvider(this));
    }
    if (typeof langs?.registerReferenceProvider === 'function') {
      this.disposables.push(langs.registerReferenceProvider(C_LANGUAGE_SELECTOR, this));
    }
    if (typeof langs?.registerDocumentFormattingEditProvider === 'function') {
      this.disposables.push(langs.registerDocumentFormattingEditProvider(C_FORMAT_SELECTOR, this));
    }
    if (typeof win?.registerFileDecorationProvider === 'function') {
      this.disposables.push(win.registerFileDecorationProvider(this));
    }
  }

  getDiagnosticCollection(): vscode.DiagnosticCollection {
    return this.diagnostics;
  }

  getLspEngine(): CAstLspEngine {
    return this.lspEngine;
  }

  getFormatEngine(): ClangFormatEngine {
    return this.formatEngine;
  }

  setTreeSitterRuntime(rt: TreeSitterRuntimeLike | undefined): void {
    this.lspEngine.attachTreeSitter(rt);
  }

  async setClangFormatWasmBytes(bytes: Uint8Array): Promise<void> {
    await this.formatEngine.loadWasmBytes(bytes);
  }

  refreshDecorations(uris?: vscode.Uri | vscode.Uri[]): void {
    this._onDidChangeFileDecorations.fire(uris);
  }

  dispose(): void {
    this.overlayIndexGeneration++;
    for (const d of this.disposables) {
      try {
        d.dispose();
      } catch {
        // 忽略释放异常
      }
    }
    this.disposables.length = 0;
  }

  private isIndexTarget(path: string): boolean {
    if (!/\.(c|h|cc|cpp|hpp)$/i.test(path)) return false;
    if (path.startsWith('tmp/')) return false;
    if (!path.includes('/')) return true;
    return INDEX_PREFIXES.some((prefix) => path === prefix || path.startsWith(prefix));
  }

  /**
   * 同步索引工作区 C/H 源码与本地构建产物，并异步分批将 `ZephyrTreeOverlay` 一级核心 SDK 文件
   * 索引进 `CAstLspEngine`（绝不阻塞 UI 线程）。
   */
  rebuildIndex(): number {
    this.symbols.clear();
    this.syncFormatConfigFromWorkspace();
    this.loadWorkspaceBuildOutputsSync();

    let count = 0;
    const allFiles = this.fs.getAllTextFiles();
    for (const [path, content] of allFiles.entries()) {
      if (!this.isIndexTarget(path)) continue;
      count += this.indexFileContent(path, content);
    }

    // 异步分批索引 Overlay 一级离线 SDK 文件 + 补齐基线生成配置（不阻塞 UI）
    this.overlayIndexPromise = this.indexOverlaySdkFilesBatched();
    return count;
  }

  /**
   * 显式刷新构建产物（`compile_commands.json`、`.config`、`zephyr.dts`、`autoconf.h`）与 Overlay 一级索引。
   */
  async refreshFromBuildOutputs(): Promise<BuildOutputsRefreshReport> {
    this.syncFormatConfigFromWorkspace();

    let compileCommandsLoaded = false;
    if (this.fs.hasFile('build/compile_commands.json')) {
      const jsonText = this.fs.readTextFile('build/compile_commands.json');
      const res = this.lspEngine.loadCompileCommands(jsonText);
      compileCommandsLoaded = res.entriesCount > 0;
    }

    const genCounts = await this.loadGeneratedConfigsWithOverlayFallback();
    this.overlayIndexPromise = this.indexOverlaySdkFilesBatched();
    const overlayIndexedFiles = await this.overlayIndexPromise;

    return {
      compileCommandsLoaded,
      kconfigCount: genCounts.kconfigCount,
      dtsLabelCount: genCounts.dtsLabelCount,
      dtsAliasCount: genCounts.dtsAliasCount,
      overlayIndexedFiles,
    };
  }

  async waitForOverlayIndexing(): Promise<number> {
    return this.overlayIndexPromise;
  }

  private syncFormatConfigFromWorkspace(): void {
    const cfg = this.resolveClangFormatConfig();
    this.formatEngine.setDefaultClangFormatConfig(cfg);
  }

  private loadWorkspaceBuildOutputsSync(): void {
    if (this.fs.hasFile('build/compile_commands.json')) {
      try {
        this.lspEngine.loadCompileCommands(this.fs.readTextFile('build/compile_commands.json'));
      } catch {
        // 忽略损坏的 compile_commands.json
      }
    }

    const autoconfPath = 'build/zephyr/include/generated/zephyr/autoconf.h';
    const dotConfigPath = 'build/zephyr/.config';
    const zephyrDtsPath = 'build/zephyr/zephyr.dts';

    const autoconfH = this.fs.hasFile(autoconfPath)
      ? this.fs.readTextFile(autoconfPath)
      : undefined;
    const dotConfig = this.fs.hasFile(dotConfigPath)
      ? this.fs.readTextFile(dotConfigPath)
      : undefined;
    const zephyrDts = this.fs.hasFile(zephyrDtsPath)
      ? this.fs.readTextFile(zephyrDtsPath)
      : undefined;

    if (autoconfH !== undefined || dotConfig !== undefined || zephyrDts !== undefined) {
      this.lspEngine.loadGeneratedConfig(autoconfH, dotConfig, zephyrDts, {
        autoconfPath,
        dotConfigPath,
        zephyrDtsPath,
      });
    }
  }

  private async loadGeneratedConfigsWithOverlayFallback(): Promise<{
    kconfigCount: number;
    dtsLabelCount: number;
    dtsAliasCount: number;
  }> {
    const overlay = this.fs.getZephyrOverlay();

    let autoconfPath = 'build/zephyr/include/generated/zephyr/autoconf.h';
    let dotConfigPath = 'build/zephyr/.config';
    let zephyrDtsPath = 'build/zephyr/zephyr.dts';

    let autoconfH: string | undefined = this.fs.hasFile(autoconfPath)
      ? this.fs.readTextFile(autoconfPath)
      : undefined;
    let dotConfig: string | undefined = this.fs.hasFile(dotConfigPath)
      ? this.fs.readTextFile(dotConfigPath)
      : undefined;
    let zephyrDts: string | undefined = this.fs.hasFile(zephyrDtsPath)
      ? this.fs.readTextFile(zephyrDtsPath)
      : undefined;

    if (overlay) {
      if (autoconfH === undefined) {
        const candidate = 'sdk/generated/zephyr/autoconf.h';
        const text = await overlay.readText(candidate).catch(() => null);
        if (text !== null) {
          autoconfH = text;
          autoconfPath = candidate;
        }
      }
      if (dotConfig === undefined) {
        const candidate = 'sdk/generated/.config';
        const text = await overlay.readText(candidate).catch(() => null);
        if (text !== null) {
          dotConfig = text;
          dotConfigPath = candidate;
        }
      }
      if (zephyrDts === undefined) {
        const candidate = 'sdk/generated/zephyr.dts';
        const text = await overlay.readText(candidate).catch(() => null);
        if (text !== null) {
          zephyrDts = text;
          zephyrDtsPath = candidate;
        }
      }
    }

    if (autoconfH === undefined && dotConfig === undefined && zephyrDts === undefined) {
      return { kconfigCount: 0, dtsLabelCount: 0, dtsAliasCount: 0 };
    }

    return this.lspEngine.loadGeneratedConfig(autoconfH, dotConfig, zephyrDts, {
      autoconfPath,
      dotConfigPath,
      zephyrDtsPath,
    });
  }

  private async indexOverlaySdkFilesBatched(): Promise<number> {
    const overlay = this.fs.getZephyrOverlay();
    if (!overlay) return 0;

    const gen = ++this.overlayIndexGeneration;

    // 若本地 build/ 尚无生成配置，优先用 Overlay 中的 sdk/generated/{.config,zephyr.dts,autoconf.h} 补齐
    await this.loadGeneratedConfigsWithOverlayFallback();
    if (gen !== this.overlayIndexGeneration) return 0;

    const candidates: string[] = [];
    for (const p of overlay.listAllLoadedPaths()) {
      if (!/\.(c|h|cc|cpp|hpp|inl)$/i.test(p)) continue;
      const st = overlay.stat(p);
      // 仅索引离线已装载的一级 SDK 文件与已解锁覆写文件，绝不触发二级网络风暴
      if (!st || st.type !== 'file') continue;
      if (st.tier !== 'sdk' && !st.overridden) continue;
      candidates.push(p);
    }

    if (candidates.length === 0) return 0;

    candidates.sort(
      (a, b) => scoreOverlayPriority(b) - scoreOverlayPriority(a) || a.localeCompare(b)
    );
    const selected = candidates.slice(0, MAX_OVERLAY_INDEX_FILES);

    let indexedCount = 0;
    for (let i = 0; i < selected.length; i += OVERLAY_INDEX_BATCH_SIZE) {
      if (gen !== this.overlayIndexGeneration) return indexedCount;
      const batch = selected.slice(i, i + OVERLAY_INDEX_BATCH_SIZE);
      for (const p of batch) {
        try {
          const text = await overlay.readText(p);
          if (gen !== this.overlayIndexGeneration) return indexedCount;
          if (text !== null) {
            this.lspEngine.indexFile(p, text);
            indexedCount++;
          }
        } catch {
          // 忽略单个文件解码或读取异常
        }
      }
      if (i + OVERLAY_INDEX_BATCH_SIZE < selected.length) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    return indexedCount;
  }

  indexFileContent(rawPath: string, content: string): number {
    const path = normalizeMamboPath(rawPath);
    if (!path) return 0;

    // 同步索引至 CAstLspEngine
    this.lspEngine.indexFile(path, content);

    // 保留旧版轻量符号表以向后兼容 lookup()
    for (const [name, list] of this.symbols.entries()) {
      const filtered = list.filter((s) => s.file !== path);
      if (filtered.length === 0) this.symbols.delete(name);
      else this.symbols.set(name, filtered);
    }

    const lines = content.split('\n');
    let added = 0;
    const addSym = (sym: IndexedSymbol) => {
      const list = this.symbols.get(sym.name) ?? [];
      list.push(sym);
      this.symbols.set(sym.name, list);
      added++;
    };

    const macroRe = /^\s*#define\s+([A-Za-z_]\w*)(\([^)]*\))?\s*(.*)$/;
    const fnRe =
      /^\s*(?:static\s+|inline\s+|extern\s+|const\s+)*[A-Za-z_][\w\s\*]*\b([A-Za-z_]\w*)\s*\(([^;{}]*)\)\s*(?:;|\{)?\s*$/;
    const typeRe = /^\s*(?:typedef\s+)?(?:struct|union|enum)\s+([A-Za-z_]\w*)\b/;
    const typedefAliasRe = /^\s*typedef\s+.*\b([A-Za-z_]\w*)\s*;/;
    const keywords = new Set(['if', 'for', 'while', 'switch', 'return', 'sizeof']);

    for (let i = 0; i < lines.length; i++) {
      const line = lines[i];
      const mMacro = macroRe.exec(line);
      if (mMacro) {
        const [, name, params = '', value = ''] = mMacro;
        addSym({
          name,
          kind: 'macro',
          file: path,
          line: i,
          signature: `#define ${name}${params}${value ? ` ${value.trim()}` : ''}`,
        });
        continue;
      }

      const mType = typeRe.exec(line);
      if (mType) {
        addSym({
          name: mType[1],
          kind: line.includes('enum ') ? 'enum' : 'type',
          file: path,
          line: i,
          signature: line.trim(),
        });
        continue;
      }

      const mAlias = typedefAliasRe.exec(line);
      if (mAlias) {
        addSym({
          name: mAlias[1],
          kind: 'type',
          file: path,
          line: i,
          signature: line.trim(),
        });
        continue;
      }

      const mFn = fnRe.exec(line);
      if (
        mFn &&
        !keywords.has(mFn[1]) &&
        !line.trimStart().startsWith('//') &&
        !line.trimStart().startsWith('*')
      ) {
        addSym({
          name: mFn[1],
          kind: 'function',
          file: path,
          line: i,
          signature: line.trim().replace(/\{$/, '').trim(),
        });
      }
    }

    return added;
  }

  lookup(name: string): IndexedSymbol[] {
    return this.symbols.get(name) ?? [];
  }

  private toVscodeLocation(loc: LspLocation | LspReference): vscode.Location {
    const uri = this.fs.toUri(loc.path);
    const endLine = 'endLine' in loc ? loc.endLine : loc.line;
    const endCol = loc.endCol;
    const range = new vscode.Range(loc.line, loc.col, endLine, endCol);
    return new vscode.Location(uri, range);
  }

  // ==================== 1~3. Definition / Declaration / Implementation ====================

  provideDefinition(
    document: vscode.TextDocument,
    position: vscode.Position
  ): vscode.Location[] | undefined {
    const path = normalizeMamboPath(document.uri.path);
    const locs = this.lspEngine.getDefinitions(
      path,
      position.line,
      position.character,
      document.getText()
    );
    if (locs.length > 0) {
      return locs.map((loc) => this.toVscodeLocation(loc));
    }

    // 轻量符号表回退
    const wordRange = document.getWordRangeAtPosition(position, /[A-Za-z_]\w*/);
    if (!wordRange) return undefined;
    const word = document.getText(wordRange);
    const hits = this.symbols.get(word);
    if (!hits || hits.length === 0) return undefined;

    return hits.map(
      (h) => new vscode.Location(this.fs.toUri(h.file), new vscode.Position(h.line, 0))
    );
  }

  provideDeclaration(
    document: vscode.TextDocument,
    position: vscode.Position
  ): vscode.Location[] | undefined {
    const path = normalizeMamboPath(document.uri.path);
    const locs = this.lspEngine.getDeclarations(
      path,
      position.line,
      position.character,
      document.getText()
    );
    return locs.length > 0 ? locs.map((loc) => this.toVscodeLocation(loc)) : undefined;
  }

  provideImplementation(
    document: vscode.TextDocument,
    position: vscode.Position
  ): vscode.Location[] | undefined {
    const path = normalizeMamboPath(document.uri.path);
    const locs = this.lspEngine.getImplementations(
      path,
      position.line,
      position.character,
      document.getText()
    );
    return locs.length > 0 ? locs.map((loc) => this.toVscodeLocation(loc)) : undefined;
  }

  // ==================== 4. Hover ====================

  provideHover(document: vscode.TextDocument, position: vscode.Position): vscode.Hover | undefined {
    const path = normalizeMamboPath(document.uri.path);
    const res = this.lspEngine.getHover(
      path,
      position.line,
      position.character,
      document.getText()
    );
    if (res) {
      const md = new vscode.MarkdownString(res.markdown);
      md.isTrusted = false;
      const range = res.range
        ? new vscode.Range(res.range.line, res.range.col, res.range.line, res.range.endCol)
        : undefined;
      return new vscode.Hover(md, range);
    }

    const wordRange = document.getWordRangeAtPosition(position, /[A-Za-z_]\w*/);
    if (!wordRange) return undefined;
    const word = document.getText(wordRange);
    const hits = this.symbols.get(word);
    if (!hits || hits.length === 0) return undefined;

    const md = new vscode.MarkdownString();
    md.isTrusted = false;
    for (const h of hits.slice(0, 4)) {
      md.appendCodeblock(h.signature, 'c');
      md.appendMarkdown(`*${h.kind}* — \`${h.file}:${h.line + 1}\`\n\n`);
    }
    return new vscode.Hover(md, wordRange);
  }

  // ==================== 5. Completion ====================

  provideCompletionItems(
    document: vscode.TextDocument,
    position: vscode.Position
  ): vscode.CompletionItem[] | undefined {
    const path = normalizeMamboPath(document.uri.path);
    const items = this.lspEngine.getCompletions(
      path,
      position.line,
      position.character,
      document.getText()
    );
    if (items.length === 0) return undefined;

    const CompletionItemCtor = (
      vscode as unknown as { CompletionItem?: typeof vscode.CompletionItem }
    ).CompletionItem;
    const MarkdownStringCtor = (
      vscode as unknown as { MarkdownString?: typeof vscode.MarkdownString }
    ).MarkdownString;

    return items.map((item) => {
      const kind = mapCompletionKind(item.kind);
      const ci =
        typeof CompletionItemCtor === 'function'
          ? new CompletionItemCtor(item.label, kind)
          : ({ label: item.label, kind } as vscode.CompletionItem);
      if (item.detail) ci.detail = item.detail;
      if (item.documentation) {
        if (typeof MarkdownStringCtor === 'function') {
          const docMd = new MarkdownStringCtor(item.documentation);
          docMd.isTrusted = false;
          ci.documentation = docMd;
        } else {
          ci.documentation = item.documentation;
        }
      }
      if (item.insertText) ci.insertText = item.insertText;
      const sortRank = Math.max(0, 99999 - Math.round(item.sortScore));
      ci.sortText = String(sortRank).padStart(6, '0');
      return ci;
    });
  }

  // ==================== 6. Signature Help ====================

  provideSignatureHelp(
    document: vscode.TextDocument,
    position: vscode.Position
  ): vscode.SignatureHelp | undefined {
    const path = normalizeMamboPath(document.uri.path);
    const help = this.lspEngine.getSignatureHelp(
      path,
      position.line,
      position.character,
      document.getText()
    );
    if (!help || help.signatures.length === 0) return undefined;

    const SigHelpCtor = (vscode as unknown as { SignatureHelp?: typeof vscode.SignatureHelp })
      .SignatureHelp;
    const SigInfoCtor = (
      vscode as unknown as { SignatureInformation?: typeof vscode.SignatureInformation }
    ).SignatureInformation;
    const ParamInfoCtor = (
      vscode as unknown as { ParameterInformation?: typeof vscode.ParameterInformation }
    ).ParameterInformation;
    const MarkdownStringCtor = (
      vscode as unknown as { MarkdownString?: typeof vscode.MarkdownString }
    ).MarkdownString;

    const result =
      typeof SigHelpCtor === 'function'
        ? new SigHelpCtor()
        : ({
            signatures: [],
            activeSignature: 0,
            activeParameter: 0,
          } as vscode.SignatureHelp);

    result.signatures = help.signatures.map((sig) => {
      const docVal =
        sig.documentation && typeof MarkdownStringCtor === 'function'
          ? Object.assign(new MarkdownStringCtor(sig.documentation), { isTrusted: false })
          : sig.documentation;
      const sigInfo =
        typeof SigInfoCtor === 'function'
          ? new SigInfoCtor(sig.label, docVal)
          : ({ label: sig.label, documentation: docVal, parameters: [] } as vscode.SignatureInformation);
      sigInfo.parameters = sig.parameters.map((p) =>
        typeof ParamInfoCtor === 'function'
          ? new ParamInfoCtor(p.label, p.documentation)
          : ({ label: p.label, documentation: p.documentation } as vscode.ParameterInformation)
      );
      return sigInfo;
    });
    result.activeSignature = help.activeSignature;
    result.activeParameter = help.activeParameter;
    return result;
  }

  // ==================== 7. Document Symbols ====================

  provideDocumentSymbols(document: vscode.TextDocument): vscode.DocumentSymbol[] {
    const path = normalizeMamboPath(document.uri.path);
    const symbols = this.lspEngine.getDocumentSymbols(path, document.getText());
    return symbols.map((sym) => this.toVscodeDocumentSymbol(sym));
  }

  private toVscodeDocumentSymbol(sym: LspDocumentSymbol): vscode.DocumentSymbol {
    const startLine = Math.max(0, sym.line);
    const startCol = Math.max(0, sym.col);
    const endLine = Math.max(startLine, sym.endLine);
    const endCol = endLine === startLine ? Math.max(startCol, sym.endCol) : Math.max(0, sym.endCol);

    const selLine = Math.min(endLine, Math.max(startLine, sym.selectionLine));
    const selCol =
      selLine === startLine
        ? Math.max(startCol, sym.selectionCol)
        : Math.max(0, sym.selectionCol);
    const selEndCol =
      selLine === endLine ? Math.min(endCol, selCol + sym.name.length) : selCol + sym.name.length;

    const fullRange = new vscode.Range(startLine, startCol, endLine, endCol);
    const selectionRange = new vscode.Range(
      selLine,
      selCol,
      selLine,
      Math.max(selCol, selEndCol)
    );

    const DocSymCtor = (vscode as unknown as { DocumentSymbol?: typeof vscode.DocumentSymbol })
      .DocumentSymbol;
    const node =
      typeof DocSymCtor === 'function'
        ? new DocSymCtor(
            sym.name,
            sym.detail ?? '',
            mapSymbolKind(sym.kind),
            fullRange,
            selectionRange
          )
        : ({
            name: sym.name,
            detail: sym.detail ?? '',
            kind: mapSymbolKind(sym.kind),
            range: fullRange,
            selectionRange,
            children: [],
          } as vscode.DocumentSymbol);

    if (sym.children && sym.children.length > 0) {
      node.children = sym.children.map((child) => this.toVscodeDocumentSymbol(child));
    }
    return node;
  }

  // ==================== 8. Workspace Symbols ====================

  provideWorkspaceSymbols(query: string): vscode.SymbolInformation[] {
    const items = this.lspEngine.searchWorkspaceSymbols(query, 80);
    const SymInfoCtor = (
      vscode as unknown as { SymbolInformation?: typeof vscode.SymbolInformation }
    ).SymbolInformation;

    return items.map((item) => {
      const loc = new vscode.Location(
        this.fs.toUri(item.path),
        new vscode.Range(item.line, item.col, item.line, item.col + item.name.length)
      );
      const container = item.containerName ?? item.path;
      return typeof SymInfoCtor === 'function'
        ? new SymInfoCtor(item.name, mapSymbolKind(item.kind), container, loc)
        : ({
            name: item.name,
            kind: mapSymbolKind(item.kind),
            containerName: container,
            location: loc,
          } as vscode.SymbolInformation);
    });
  }

  // ==================== 9. References ====================

  provideReferences(
    document: vscode.TextDocument,
    position: vscode.Position,
    _context: vscode.ReferenceContext
  ): vscode.Location[] {
    const path = normalizeMamboPath(document.uri.path);
    const refs = this.lspEngine.findReferences(
      path,
      position.line,
      position.character,
      document.getText()
    );
    return refs.map((ref) => this.toVscodeLocation(ref));
  }

  // ==================== 10. Document Formatting (.clang-format) ====================

  private resolveClangFormatConfig(rawPath?: string): string | undefined {
    const norm = rawPath ? normalizeMamboPath(rawPath) : '';
    if (norm) {
      const parts = norm.split('/');
      parts.pop();
      while (parts.length > 0) {
        const candidate = `${parts.join('/')}/.clang-format`;
        if (this.fs.hasFile(candidate)) {
          return this.fs.readTextFile(candidate);
        }
        parts.pop();
      }
    }
    if (this.fs.hasFile('.clang-format')) {
      return this.fs.readTextFile('.clang-format');
    }
    if (this.fs.hasFile('_clang-format')) {
      return this.fs.readTextFile('_clang-format');
    }
    return undefined;
  }

  async formatCode(code: string, filename = 'main.c'): Promise<ClangFormatResult> {
    const norm = normalizeMamboPath(filename) || 'main.c';
    const clangFormatConfig = this.resolveClangFormatConfig(norm);
    return this.formatEngine.format(code, {
      filename: norm,
      clangFormatConfig,
    });
  }

  async formatDocument(doc: vscode.TextDocument): Promise<DocumentFormatResult> {
    const path = normalizeMamboPath(doc.uri.path) || 'main.c';
    const original = doc.getText();
    const res = await this.formatCode(original, path);
    if (!res.changed) {
      return { ...res, edits: [] };
    }

    const lastLine = Math.max(0, doc.lineCount - 1);
    const lastLineLen =
      typeof doc.lineAt === 'function'
        ? doc.lineAt(lastLine).text.length
        : (original.split('\n')[lastLine]?.length ?? 0);
    const fullRange = new vscode.Range(0, 0, lastLine, lastLineLen);
    const TextEditCtor = (vscode as unknown as { TextEdit?: typeof vscode.TextEdit }).TextEdit;
    const edit =
      typeof TextEditCtor?.replace === 'function'
        ? TextEditCtor.replace(fullRange, res.formatted)
        : ({ range: fullRange, newText: res.formatted } as vscode.TextEdit);

    return {
      ...res,
      edits: [edit],
    };
  }

  async provideDocumentFormattingEdits(document: vscode.TextDocument): Promise<vscode.TextEdit[]> {
    const res = await this.formatDocument(document);
    return res.edits;
  }

  // ==================== 11. File Decoration Provider (SDK / RO / OVR) ====================

  provideFileDecoration(uri: vscode.Uri): vscode.FileDecoration | undefined {
    if (uri.scheme !== MAMBO_FS_SCHEME) return undefined;
    const path = normalizeMamboPath(uri.path);
    if (!isSdkOverlayPath(path)) return undefined;

    const overlay = this.fs.getZephyrOverlay();
    if (!overlay) return undefined;

    let badge: OverlayDecoration | undefined = overlay.getDecoration(path);
    if (!badge) {
      const st = overlay.stat(path);
      if (st?.type === 'directory') {
        const hasOverrideInside = overlay
          .listOverrides()
          .some((ovr) => ovr.path === path || ovr.path.startsWith(`${path}/`));
        if (hasOverrideInside) {
          badge = 'OVR';
        } else if (
          path === 'sdk/generated' ||
          path.startsWith('sdk/generated/') ||
          path === 'modules' ||
          path.startsWith('modules/')
        ) {
          badge = 'SDK';
        } else {
          const children = overlay.readDirectory(path);
          badge =
            path === 'zephyr' || children.some((c) => c.tier === 'sdk') ? 'SDK' : 'RO';
        }
      }
    }

    if (!badge) return undefined;

    // VS Code FileDecoration.badge 硬性限制长度 <= 2 字符（超长会被宿主丢弃并输出 INVALID decoration）
    const shortBadge = badge === 'OVR' ? 'OV' : badge === 'SDK' ? 'SD' : 'RO';

    const tooltip =
      badge === 'OVR'
        ? '[OVR] 已解锁 SDK Override 覆写（仅生效于本地构建与独立 .patch，不污染 Mambo 主仓 PR）'
        : badge === 'SDK'
          ? '[SDK] 当前板卡离线参编只读 SDK / 生成文件（右键或编辑器顶栏可解锁覆写）'
          : '[RO] 上游完整 Zephyr 仓库只读参考文件（按需懒加载，不污染 Mambo 主仓 PR）';

    const colorId =
      badge === 'OVR'
        ? 'gitDecoration.modifiedResourceForeground'
        : badge === 'SDK'
          ? 'charts.blue'
          : 'descriptionForeground';

    const ThemeColorCtor = (vscode as unknown as { ThemeColor?: typeof vscode.ThemeColor })
      .ThemeColor;
    const color = typeof ThemeColorCtor === 'function' ? new ThemeColorCtor(colorId) : undefined;

    const FileDecoCtor = (vscode as unknown as { FileDecoration?: typeof vscode.FileDecoration })
      .FileDecoration;
    if (typeof FileDecoCtor === 'function') {
      const deco = new FileDecoCtor(shortBadge, tooltip, color);
      deco.propagate = false;
      return deco;
    }

    return {
      badge: shortBadge,
      tooltip,
      color,
      propagate: false,
    } as vscode.FileDecoration;
  }

  // ==================== MCP 统一 LSP 查询入口（mambo_lsp_query） ====================

  private async resolveDocumentContent(path: string, explicitContent?: string): Promise<string> {
    if (explicitContent !== undefined) return explicitContent;
    if (!path) return '';

    const openDocs = (vscode.workspace as unknown as { textDocuments?: vscode.TextDocument[] })
      ?.textDocuments;
    if (Array.isArray(openDocs)) {
      const openDoc = openDocs.find((d) => normalizeMamboPath(d.uri.path) === path);
      if (openDoc) return openDoc.getText();
    }

    if (this.fs.hasFile(path)) {
      return this.fs.readTextFile(path);
    }

    const overlay = this.fs.getZephyrOverlay();
    if (overlay) {
      const text = await overlay.readText(path).catch(() => null);
      if (text !== null) return text;
    }

    return '';
  }

  /**
   * 面向第 29 MCP 工具 `mambo_lsp_query` 与外部调用方的统一 AST/LSP/Format 查询入口。
   */
  async queryLsp(req: MamboLspQueryRequest): Promise<MamboLspQueryResult> {
    await this.overlayIndexPromise.catch(() => 0);

    const action = normalizeLspAction(req.action);
    const normPath = req.path ? normalizeMamboPath(req.path) : '';
    const offset = req.oneBased ? 1 : 0;
    const line = Math.max(0, Math.floor((req.line ?? 0) - offset));
    const rawCol = req.col ?? req.column ?? 0;
    const col = Math.max(0, Math.floor(rawCol - offset));
    const limit = typeof req.limit === 'number' && req.limit > 0 ? Math.floor(req.limit) : undefined;

    if (action === 'workspaceSymbols') {
      return {
        action,
        workspaceSymbols: this.lspEngine.searchWorkspaceSymbols(req.query ?? '', limit ?? 50),
      };
    }

    const content = await this.resolveDocumentContent(normPath, req.content);

    switch (action) {
      case 'definition':
        return {
          action,
          path: normPath,
          locations: this.lspEngine.getDefinitions(normPath, line, col, content),
        };
      case 'declaration':
        return {
          action,
          path: normPath,
          locations: this.lspEngine.getDeclarations(normPath, line, col, content),
        };
      case 'implementation':
        return {
          action,
          path: normPath,
          locations: this.lspEngine.getImplementations(normPath, line, col, content),
        };
      case 'hover':
        return {
          action,
          path: normPath,
          hover: this.lspEngine.getHover(normPath, line, col, content),
        };
      case 'completion':
        return {
          action,
          path: normPath,
          items: this.lspEngine.getCompletions(normPath, line, col, content, limit ?? 80),
        };
      case 'signature':
        return {
          action,
          path: normPath,
          signatureHelp: this.lspEngine.getSignatureHelp(normPath, line, col, content),
        };
      case 'documentSymbols':
        return {
          action,
          path: normPath,
          documentSymbols: this.lspEngine.getDocumentSymbols(normPath, content),
        };
      case 'references':
        return {
          action,
          path: normPath,
          references: this.lspEngine.findReferences(normPath, line, col, content),
        };
      case 'activeMacros': {
        const snap = this.lspEngine.evaluateActiveMacros(normPath);
        return {
          action,
          path: normPath,
          activeMacros: {
            macros: snap.macros,
            inactiveRanges: snap.analyzeInactiveRanges(content),
          },
        };
      }
      case 'format':
        return {
          action,
          path: normPath,
          format: await this.formatCode(content, normPath || 'main.c'),
        };
    }
  }

  /**
   * 保存 `.c/.h` 时更新符号索引，并调用 Wasm `-fsyntax-only`（如可用）将真实诊断写入 DiagnosticCollection；
   * 保存 `.clang-format` 或构建产物时自动刷新格式化配置与编译数据库。
   */
  async handleDocumentSave(document: vscode.TextDocument): Promise<void> {
    const path = normalizeMamboPath(document.uri.path);
    const text = document.getText();

    if (path.endsWith('.clang-format') || path.endsWith('_clang-format')) {
      this.syncFormatConfigFromWorkspace();
      return;
    }

    if (
      path === 'build/compile_commands.json' ||
      path === 'build/zephyr/.config' ||
      path === 'build/zephyr/zephyr.dts' ||
      path === 'build/zephyr/include/generated/zephyr/autoconf.h'
    ) {
      await this.refreshFromBuildOutputs();
      return;
    }

    if (!/\.(c|h|cc|cpp|hpp)$/i.test(path)) return;

    if (this.isIndexTarget(path) || isSdkOverlayPath(path)) {
      this.indexFileContent(path, text);
    } else {
      this.lspEngine.indexFile(path, text);
    }

    const core = this.getCoreAdapter();
    if (!core?.syntaxCheckFile) {
      return;
    }

    try {
      const results = await core.syntaxCheckFile(path, text, this.getBoard());
      const diags = results.map((d) => {
        const line = Math.max(0, d.line - 1);
        const col = Math.max(0, d.column - 1);
        const range = new vscode.Range(line, col, line, col + 1);
        const sev =
          d.severity === 'error'
            ? vscode.DiagnosticSeverity.Error
            : d.severity === 'warning'
              ? vscode.DiagnosticSeverity.Warning
              : vscode.DiagnosticSeverity.Information;
        const diag = new vscode.Diagnostic(range, d.message, sev);
        diag.source = 'mambo-wasm-clang';
        return diag;
      });
      this.diagnostics.set(document.uri, diags);
    } catch {
      // Wasm syntax check 不可用时不写入伪造错误
    }
  }
}
