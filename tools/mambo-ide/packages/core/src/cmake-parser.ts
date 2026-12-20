// SPDX-License-Identifier: Apache-2.0
/**
 * 轻量级 Zephyr / Mambo `CMakeLists.txt` 解析器
 *
 * 支持：
 * - `set(VAR val1 val2 ...)` 及 `${VAR}` 基础变量展开（含递归展开与防环保护）
 * - `target_sources(target [PRIVATE|PUBLIC|INTERFACE] ...)`
 * - `file(GLOB | GLOB_RECURSE VAR [CONFIGURE_DEPENDS] [RELATIVE dir] patterns...)`
 * - `target_include_directories(target [PRIVATE|PUBLIC|INTERFACE] ...)`
 * - `zephyr_library_sources(...)`
 * - `zephyr_library_sources_ifdef(CONFIG_* ...)`
 * - `zephyr_include_directories(...)`
 */

import { normalizePosixPath, type KconfigMap } from './types.ts';

export interface CMakeParseOptions {
  /** 当前 CMakeLists.txt 所在目录（相对工程根目录） */
  baseDir?: string;
  /** 工程全部文件路径列表，供 `file(GLOB ...)` 匹配 */
  availableFiles?: readonly string[];
  /** 可选：读取子目录 CMakeLists.txt 或 include(.cmake) 文件 */
  readFile?: (posixPath: string) => string | undefined;
  /** 初始预定义 CMake 变量（例如 CMAKE_CURRENT_SOURCE_DIR、ZEPHYR_BASE） */
  variables?: Record<string, string | string[]>;
  /** Kconfig 键值表，用于评估 `zephyr_library_sources_ifdef(CONFIG_*)` */
  kconfig?: KconfigMap;
}

export interface CMakeConditionalSource {
  configKey: string;
  path: string;
  enabled: boolean;
}

export interface CMakeParseResult {
  sources: string[];
  conditionalSources: CMakeConditionalSource[];
  includeDirs: string[];
  defines: string[];
  compileOptions: string[];
  subdirectories: string[];
  includedFiles: string[];
  variables: Record<string, string[]>;
}

interface CMakeCommand {
  name: string;
  args: string[];
}

const SCOPE_KEYWORDS = new Set(['PRIVATE', 'PUBLIC', 'INTERFACE', 'SYSTEM', 'BEFORE', 'AFTER']);

function stripLineComments(input: string): string {
  const out: string[] = [];
  let inQuote = false;
  let escape = false;
  for (let i = 0; i < input.length; i++) {
    const ch = input[i];
    if (inQuote) {
      out.push(ch);
      if (escape) {
        escape = false;
      } else if (ch === '\\') {
        escape = true;
      } else if (ch === '"') {
        inQuote = false;
      }
      continue;
    }
    if (ch === '"') {
      inQuote = true;
      out.push(ch);
    } else if (ch === '#') {
      // 跳过行尾注释
      while (i < input.length && input[i] !== '\n') i++;
      if (i < input.length) out.push('\n');
    } else {
      out.push(ch);
    }
  }
  return out.join('');
}

function tokenizeArgs(raw: string): string[] {
  const tokens: string[] = [];
  let i = 0;
  const len = raw.length;
  while (i < len) {
    while (i < len && /\s/.test(raw[i])) i++;
    if (i >= len) break;
    if (raw[i] === '"') {
      i++;
      let buf = '';
      while (i < len && raw[i] !== '"') {
        if (raw[i] === '\\' && i + 1 < len) {
          const next = raw[i + 1];
          if (next === 'n') buf += '\n';
          else if (next === 't') buf += '\t';
          else buf += next;
          i += 2;
        } else {
          buf += raw[i++];
        }
      }
      if (i < len && raw[i] === '"') i++;
      tokens.push(buf);
    } else {
      let buf = '';
      while (i < len && !/\s/.test(raw[i])) {
        buf += raw[i++];
      }
      tokens.push(buf);
    }
  }
  return tokens;
}

function parseCommands(content: string): CMakeCommand[] {
  const cleaned = stripLineComments(content);
  const cmds: CMakeCommand[] = [];
  let i = 0;
  const len = cleaned.length;

  while (i < len) {
    while (i < len && /\s/.test(cleaned[i])) i++;
    if (i >= len) break;

    const nameStart = i;
    while (i < len && /[A-Za-z0-9_]/.test(cleaned[i])) i++;
    const name = cleaned.slice(nameStart, i).toLowerCase();
    while (i < len && /\s/.test(cleaned[i])) i++;

    if (!name || cleaned[i] !== '(') {
      while (i < len && cleaned[i] !== '\n') i++;
      continue;
    }

    i++; // 跳过 '('
    let depth = 1;
    let inQuote = false;
    let escape = false;
    const argsStart = i;
    while (i < len && depth > 0) {
      const ch = cleaned[i];
      if (inQuote) {
        if (escape) escape = false;
        else if (ch === '\\') escape = true;
        else if (ch === '"') inQuote = false;
      } else if (ch === '"') {
        inQuote = true;
      } else if (ch === '(') {
        depth++;
      } else if (ch === ')') {
        depth--;
        if (depth === 0) break;
      }
      i++;
    }
    const rawArgs = cleaned.slice(argsStart, i);
    if (i < len && cleaned[i] === ')') i++;
    cmds.push({ name, args: tokenizeArgs(rawArgs) });
  }
  return cmds;
}

function expandTokenList(rawTokens: readonly string[], vars: Map<string, string[]>): string[] {
  const expandOne = (input: string, depth: number): string[] => {
    if (depth > 8 || !input.includes('${')) return [input];
    // 完整单项变量引用 `${VAR}` 直接展开为列表
    const wholeMatch = input.match(/^\$\{([A-Za-z0-9_]+)\}$/);
    if (wholeMatch) {
      const val = vars.get(wholeMatch[1]);
      if (!val) return [];
      return val.flatMap((v) => expandOne(v, depth + 1));
    }
    const replaced = input.replace(/\$\{([A-Za-z0-9_]+)\}/g, (_m, key: string) => {
      const val = vars.get(key);
      return val ? val.join(';') : '';
    });
    return replaced.includes('${') ? expandOne(replaced, depth + 1) : [replaced];
  };

  const out: string[] = [];
  for (const tok of rawTokens) {
    for (const expanded of expandOne(tok, 0)) {
      if (expanded.includes(';')) {
        for (const piece of expanded.split(';')) {
          if (piece) out.push(piece);
        }
      } else if (expanded) {
        out.push(expanded);
      }
    }
  }
  return out;
}

function resolvePath(baseDir: string, entry: string): string {
  const normalized = entry.replace(/\\/g, '/');
  if (normalized.startsWith('/')) {
    return normalizePosixPath(normalized);
  }
  const cleanEntry = normalizePosixPath(normalized).replace(/\/+$/, '');
  if (baseDir && (cleanEntry === baseDir || cleanEntry.startsWith(`${baseDir}/`))) {
    return cleanEntry;
  }
  const combined = baseDir ? `${baseDir}/${normalized}` : normalized;
  const parts = combined.split('/');
  const stack: string[] = [];
  for (const part of parts) {
    if (!part || part === '.') continue;
    if (part === '..') {
      if (stack.length > 0) stack.pop();
    } else {
      stack.push(part);
    }
  }
  return stack.join('/');
}

function globToRegExp(pattern: string): RegExp {
  let re = '^';
  let i = 0;
  while (i < pattern.length) {
    const ch = pattern[i];
    if (ch === '*') {
      if (pattern[i + 1] === '*') {
        // `**/` 匹配零或多级目录
        if (pattern[i + 2] === '/') {
          re += '(?:.*/)?';
          i += 3;
        } else {
          re += '.*';
          i += 2;
        }
      } else {
        re += '[^/]*';
        i++;
      }
    } else if (ch === '?') {
      re += '[^/]';
      i++;
    } else if (/[.+^${}()|[\]\\]/.test(ch)) {
      re += `\\${ch}`;
      i++;
    } else {
      re += ch;
      i++;
    }
  }
  re += '$';
  return new RegExp(re);
}

function isKconfigEnabled(configKey: string, kconfig?: KconfigMap): boolean {
  if (!kconfig) return false;
  const v = kconfig[configKey] ?? kconfig[configKey.replace(/^CONFIG_/, '')];
  return v === true || v === 'y' || v === 'm' || (typeof v === 'number' && v !== 0);
}

function pushUnique(target: string[], item: string): void {
  if (!target.includes(item)) target.push(item);
}

/**
 * 解析 Zephyr/Mambo 风格的 `CMakeLists.txt` 内容（支持递归 `add_subdirectory` / `include`）
 */
export function parseCMakeLists(content: string, options: CMakeParseOptions = {}): CMakeParseResult {
  const normalizedFiles = (options.availableFiles ?? []).map((f) => normalizePosixPath(f));
  const vars = new Map<string, string[]>();
  for (const [k, v] of Object.entries(options.variables ?? {})) {
    vars.set(k, Array.isArray(v) ? [...v] : [v]);
  }

  const sources: string[] = [];
  const conditionalSources: CMakeConditionalSource[] = [];
  const includeDirs: string[] = [];
  const defines: string[] = [];
  const compileOptions: string[] = [];
  const subdirectories: string[] = [];
  const includedFiles: string[] = [];
  const visitedFiles = new Set<string>();

  const processContent = (cmakeText: string, currentDir: string, depth: number): void => {
    if (depth > 8) return;
    const prevSourceDir = vars.get('CMAKE_CURRENT_SOURCE_DIR');
    const prevListDir = vars.get('CMAKE_CURRENT_LIST_DIR');
    vars.set('CMAKE_CURRENT_SOURCE_DIR', currentDir ? [currentDir] : ['.']);
    vars.set('CMAKE_CURRENT_LIST_DIR', currentDir ? [currentDir] : ['.']);

    for (const cmd of parseCommands(cmakeText)) {
      if (cmd.name === 'set' && cmd.args.length >= 1) {
        const varName = cmd.args[0];
        const rawVals = cmd.args.slice(1).filter((a) => a !== 'CACHE' && a !== 'FORCE' && a !== 'PARENT_SCOPE');
        vars.set(varName, expandTokenList(rawVals, vars));
        continue;
      }

      if (cmd.name === 'file' && cmd.args.length >= 3) {
        const mode = cmd.args[0].toUpperCase();
        if (mode === 'GLOB' || mode === 'GLOB_RECURSE') {
          const varName = cmd.args[1];
          let idx = 2;
          let relativeBase = '';
          while (idx < cmd.args.length) {
            const tok = cmd.args[idx].toUpperCase();
            if (tok === 'CONFIGURE_DEPENDS' || tok === 'LIST_DIRECTORIES') {
              idx++;
              if (tok === 'LIST_DIRECTORIES' && idx < cmd.args.length) idx++;
            } else if (tok === 'RELATIVE' && idx + 1 < cmd.args.length) {
              relativeBase = resolvePath(currentDir, expandTokenList([cmd.args[idx + 1]], vars)[0] ?? '');
              idx += 2;
            } else {
              break;
            }
          }
          const patterns = expandTokenList(cmd.args.slice(idx), vars);
          const matched: string[] = [];
          for (const rawPat of patterns) {
            const fullPat = resolvePath(currentDir, rawPat);
            const effectivePat =
              mode === 'GLOB_RECURSE' && !rawPat.includes('**')
                ? `${fullPat.includes('/') ? fullPat.replace(/\/([^/]+)$/, '/**/$1') : `**/${fullPat}`}`
                : fullPat;
            const re = globToRegExp(effectivePat);
            const exactRe = globToRegExp(fullPat);
            for (const file of normalizedFiles) {
              if (re.test(file) || exactRe.test(file)) {
                const outPath =
                  relativeBase && file.startsWith(`${relativeBase}/`)
                    ? file.slice(relativeBase.length + 1)
                    : file;
                pushUnique(matched, outPath);
              }
            }
          }
          matched.sort();
          vars.set(varName, matched);
        }
        continue;
      }

      if (cmd.name === 'target_sources' && cmd.args.length >= 2) {
        const items = expandTokenList(
          cmd.args.slice(1).filter((a) => !SCOPE_KEYWORDS.has(a.toUpperCase())),
          vars
        );
        for (const item of items) {
          pushUnique(sources, resolvePath(currentDir, item));
        }
        continue;
      }

      if (cmd.name === 'target_include_directories' && cmd.args.length >= 2) {
        const items = expandTokenList(
          cmd.args.slice(1).filter((a) => !SCOPE_KEYWORDS.has(a.toUpperCase())),
          vars
        );
        for (const item of items) {
          pushUnique(includeDirs, resolvePath(currentDir, item));
        }
        continue;
      }

      if (cmd.name === 'target_compile_definitions' && cmd.args.length >= 2) {
        const items = expandTokenList(
          cmd.args.slice(1).filter((a) => !SCOPE_KEYWORDS.has(a.toUpperCase())),
          vars
        );
        for (const item of items) {
          pushUnique(defines, item.startsWith('-D') ? item : `-D${item}`);
        }
        continue;
      }

      if (cmd.name === 'zephyr_compile_definitions') {
        const items = expandTokenList(cmd.args, vars);
        for (const item of items) {
          pushUnique(defines, item.startsWith('-D') ? item : `-D${item}`);
        }
        continue;
      }

      if (cmd.name === 'target_compile_options' && cmd.args.length >= 2) {
        const items = expandTokenList(
          cmd.args.slice(1).filter((a) => !SCOPE_KEYWORDS.has(a.toUpperCase())),
          vars
        );
        for (const item of items) {
          pushUnique(compileOptions, item);
        }
        continue;
      }

      if (cmd.name === 'zephyr_compile_options') {
        const items = expandTokenList(cmd.args, vars);
        for (const item of items) {
          pushUnique(compileOptions, item);
        }
        continue;
      }

      if (cmd.name === 'zephyr_library_sources') {
        const items = expandTokenList(cmd.args, vars);
        for (const item of items) {
          pushUnique(sources, resolvePath(currentDir, item));
        }
        continue;
      }

      if (cmd.name === 'zephyr_library_sources_ifdef' && cmd.args.length >= 2) {
        const configKey = cmd.args[0];
        const enabled = isKconfigEnabled(configKey, options.kconfig);
        const items = expandTokenList(cmd.args.slice(1), vars);
        for (const item of items) {
          const resolved = resolvePath(currentDir, item);
          conditionalSources.push({ configKey, path: resolved, enabled });
          if (enabled) {
            pushUnique(sources, resolved);
          }
        }
        continue;
      }

      if (cmd.name === 'zephyr_include_directories') {
        const items = expandTokenList(cmd.args, vars);
        for (const item of items) {
          pushUnique(includeDirs, resolvePath(currentDir, item));
        }
        continue;
      }

      if (cmd.name === 'add_subdirectory' && cmd.args.length >= 1) {
        const subRaw = expandTokenList([cmd.args[0]], vars)[0];
        if (!subRaw) continue;
        const subDir = resolvePath(currentDir, subRaw);
        pushUnique(subdirectories, subDir);
        const subFile = subDir ? `${subDir}/CMakeLists.txt` : 'CMakeLists.txt';
        if (options.readFile && !visitedFiles.has(subFile)) {
          const subText = options.readFile(subFile);
          if (subText !== undefined) {
            visitedFiles.add(subFile);
            processContent(subText, subDir, depth + 1);
          }
        }
        continue;
      }

      if (cmd.name === 'include' && cmd.args.length >= 1) {
        const incRaw = expandTokenList([cmd.args[0]], vars)[0];
        if (!incRaw || incRaw === 'OPTIONAL' || incRaw.startsWith('$')) continue;
        const incPath = resolvePath(currentDir, incRaw.endsWith('.cmake') ? incRaw : `${incRaw}.cmake`);
        if (options.readFile && !visitedFiles.has(incPath)) {
          const incText = options.readFile(incPath);
          if (incText !== undefined) {
            visitedFiles.add(incPath);
            pushUnique(includedFiles, incPath);
            const incDir = incPath.includes('/') ? incPath.slice(0, incPath.lastIndexOf('/')) : '';
            processContent(incText, incDir || currentDir, depth + 1);
          }
        }
      }
    }

    if (prevSourceDir) vars.set('CMAKE_CURRENT_SOURCE_DIR', prevSourceDir);
    if (prevListDir) vars.set('CMAKE_CURRENT_LIST_DIR', prevListDir);
  };

  const baseDir = normalizePosixPath(options.baseDir ?? '').replace(/\/+$/, '');
  const rootFile = baseDir ? `${baseDir}/CMakeLists.txt` : 'CMakeLists.txt';
  visitedFiles.add(rootFile);
  processContent(content, baseDir, 0);

  const variablesRecord: Record<string, string[]> = {};
  for (const [k, v] of vars.entries()) {
    variablesRecord[k] = [...v];
  }

  return {
    sources,
    conditionalSources,
    includeDirs,
    defines,
    compileOptions,
    subdirectories,
    includedFiles,
    variables: variablesRecord,
  };
}
