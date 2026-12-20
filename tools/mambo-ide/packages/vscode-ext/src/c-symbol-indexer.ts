// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import { MamboFsProvider, normalizeMamboPath } from './mambo-fs-provider';
import type { MamboCoreAdapter, SupportedBoardId } from './types';

export interface IndexedSymbol {
  name: string;
  kind: 'macro' | 'function' | 'type' | 'enum';
  file: string;
  line: number;
  signature: string;
  doc?: string;
}

const INDEX_PREFIXES = [
  'drivers/',
  'include/',
  'lib/',
  'build/zephyr/include/generated/zephyr/autoconf.h',
  'build/zephyr/include/generated/zephyr/devicetree_generated.h',
];

/**
 * 轻量 C / DeviceTree 跨文件符号索引器 + 保存时 Wasm `-fsyntax-only` 诊断回传。
 * 提供 `DefinitionProvider` 与 `HoverProvider`。
 */
export class CSymbolIndexer
  implements vscode.DefinitionProvider, vscode.HoverProvider, vscode.Disposable
{
  private readonly diagnostics: vscode.DiagnosticCollection;
  private readonly symbols = new Map<string, IndexedSymbol[]>();
  private readonly disposables: vscode.Disposable[] = [];

  constructor(
    private readonly fs: MamboFsProvider,
    private readonly getCoreAdapter: () => MamboCoreAdapter | undefined,
    private readonly getBoard: () => SupportedBoardId
  ) {
    this.diagnostics = vscode.languages.createDiagnosticCollection('mambo-c');
    this.disposables.push(
      this.diagnostics,
      vscode.workspace.onDidSaveTextDocument((doc) => {
        void this.handleDocumentSave(doc);
      }),
      vscode.languages.registerDefinitionProvider(
        [{ language: 'c' }, { language: 'cpp' }, { language: 'devicetree' }],
        this
      ),
      vscode.languages.registerHoverProvider(
        [{ language: 'c' }, { language: 'cpp' }, { language: 'devicetree' }],
        this
      )
    );
  }

  getDiagnosticCollection(): vscode.DiagnosticCollection {
    return this.diagnostics;
  }

  dispose(): void {
    for (const d of this.disposables) d.dispose();
  }

  private isIndexTarget(path: string): boolean {
    if (!/\.(c|h)$/i.test(path)) return false;
    return INDEX_PREFIXES.some((prefix) => path === prefix || path.startsWith(prefix));
  }

  rebuildIndex(): number {
    this.symbols.clear();
    let count = 0;
    const allFiles = this.fs.getAllTextFiles();
    for (const [path, content] of allFiles.entries()) {
      if (!this.isIndexTarget(path)) continue;
      count += this.indexFileContent(path, content);
    }
    return count;
  }

  indexFileContent(rawPath: string, content: string): number {
    const path = normalizeMamboPath(rawPath);
    // 清理旧条目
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
    const fnRe = /^\s*(?:static\s+|inline\s+|extern\s+|const\s+)*[A-Za-z_][\w\s\*]*\b([A-Za-z_]\w*)\s*\(([^;{}]*)\)\s*(?:;|\{)?\s*$/;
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
      if (mFn && !keywords.has(mFn[1]) && !line.trimStart().startsWith('//') && !line.trimStart().startsWith('*')) {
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

  provideDefinition(
    document: vscode.TextDocument,
    position: vscode.Position
  ): vscode.Location[] | undefined {
    const wordRange = document.getWordRangeAtPosition(position, /[A-Za-z_]\w*/);
    if (!wordRange) return undefined;
    const word = document.getText(wordRange);
    const hits = this.symbols.get(word);
    if (!hits || hits.length === 0) return undefined;

    return hits.map(
      (h) => new vscode.Location(this.fs.toUri(h.file), new vscode.Position(h.line, 0))
    );
  }

  provideHover(
    document: vscode.TextDocument,
    position: vscode.Position
  ): vscode.Hover | undefined {
    const wordRange = document.getWordRangeAtPosition(position, /[A-Za-z_]\w*/);
    if (!wordRange) return undefined;
    const word = document.getText(wordRange);
    const hits = this.symbols.get(word);
    if (!hits || hits.length === 0) return undefined;

    const md = new vscode.MarkdownString();
    md.isTrusted = false;
    const top = hits.slice(0, 4);
    for (const h of top) {
      md.appendCodeblock(h.signature, 'c');
      md.appendMarkdown(`*${h.kind}* — \`${h.file}:${h.line + 1}\`\n\n`);
    }
    return new vscode.Hover(md, wordRange);
  }

  /**
   * 保存 `.c/.h` 时更新符号索引，并调用 Wasm `-fsyntax-only`（如可用）将真实诊断写入 DiagnosticCollection
   */
  async handleDocumentSave(document: vscode.TextDocument): Promise<void> {
    if (!/\.(c|h)$/i.test(document.uri.path)) return;
    const path = normalizeMamboPath(document.uri.path);
    const text = document.getText();
    if (this.isIndexTarget(path)) {
      this.indexFileContent(path, text);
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
