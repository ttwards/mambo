// SPDX-License-Identifier: Apache-2.0
/**
 * 1:1 复刻 `Mambo/.pre-commit-config.yaml` 的纯 TS 静态质量门禁
 *
 * 检查项：
 * - 排除规则：`build/`、`.git/`、`zephyr/`、`*.patch`、`*.diff`（但显式提交 `build/` 产物会被单独拦截）
 * - `mixed-line-ending --fix=lf`：强制 LF 行尾
 * - `trailing-whitespace`：禁止行尾空格
 * - `end-of-file-fixer`：非空文本文件必须以 LF 结尾
 * - `check-added-large-files --maxkb=1024`：单文件不超过 1024KB
 * - `build/` 误入库拦截
 * - `check-merge-conflict`：拦截 Git 冲突标记
 * - `check-case-conflict`：拦截大小写文件名冲突
 * - `check-yaml --unsafe`：基础 YAML 语法校验（允许 Zephyr 自定义标签如 `!include`）
 * - Conventional Commit 标题检查与分支名前缀检查
 * - 可选 `clangFormat` 回调检查/修复 C/C++ 文件
 */

import { normalizePosixPath, toBytes, toText } from './types.ts';

export type PrecommitRuleId =
  | 'build-artifact'
  | 'check-added-large-files'
  | 'check-case-conflict'
  | 'mixed-line-ending'
  | 'trailing-whitespace'
  | 'end-of-file-fixer'
  | 'check-merge-conflict'
  | 'check-yaml'
  | 'clang-format'
  | 'conventional-commit'
  | 'branch-name';

export interface PrecommitIssue {
  rule: PrecommitRuleId;
  file: string;
  line?: number;
  severity: 'error' | 'warning';
  message: string;
}

export interface PrecommitCheckOptions {
  /** 单文件最大字节数（默认 1024 * 1024 = 1024KB） */
  maxFileBytes?: number;
  /** 可选 commit 标题校验 */
  commitTitle?: string;
  /** 可选分支名校验 */
  branchName?: string;
  /** 可选 clang-format 函数（如来自 @wasm-fmt/clang-format） */
  clangFormat?: (code: string, filename: string) => string | Promise<string>;
}

export interface PrecommitCheckResult {
  passed: boolean;
  issues: PrecommitIssue[];
  /** 可选自动修复后的文本映射（目前针对 clang-format 或行尾规范） */
  formattedFiles: Record<string, string>;
}

const EXCLUDED_RE = /^(?:build\/|\.git\/|zephyr\/|.*\.patch$|.*\.diff$)/;
const BINARY_EXT_RE = /\.(?:png|jpg|jpeg|gif|ico|webp|wasm|gz|zip|bin|elf|a|o|pdf|ttf|woff2?)$/i;
const C_CPP_EXT_RE = /\.(?:c|cc|cpp|cxx|h|hh|hpp|hxx)$/i;
const YAML_EXT_RE = /\.(?:ya?ml)$/i;
const MERGE_CONFLICT_RE = /^(?:<{7}(?:\s|$)|={7}$|>{7}(?:\s|$))/;
const CONVENTIONAL_COMMIT_RE =
  /^(?:feat|fix|docs|style|refactor|perf|test|build|ci|chore|revert)(?:\([a-zA-Z0-9_./-]+\))?!?: .{1,100}$/;
const BRANCH_NAME_RE =
  /^(?:main|master|develop|(?:feat|fix|docs|style|refactor|perf|test|build|ci|chore|release|hotfix)\/[a-z0-9._-]+)$/;

/** 基础 YAML 语法校验（允许 `--unsafe` 自定义标签） */
export function validateBasicYaml(content: string, file: string): PrecommitIssue[] {
  const issues: PrecommitIssue[] = [];
  const lines = content.split('\n');
  let blockScalarIndent: number | null = null;

  for (let i = 0; i < lines.length; i++) {
    const raw = lines[i];
    const lineNo = i + 1;
    const trimmed = raw.trim();
    if (!trimmed || trimmed.startsWith('#') || trimmed === '---' || trimmed === '...') {
      continue;
    }

    const indent = raw.search(/\S/);
    if (blockScalarIndent !== null) {
      if (indent > blockScalarIndent) continue;
      blockScalarIndent = null;
    }

    if (raw.slice(0, indent).includes('\t')) {
      issues.push({
        rule: 'check-yaml',
        file,
        line: lineNo,
        severity: 'error',
        message: 'YAML 缩进禁止使用 Tab 字符',
      });
    }

    // 检查未闭合引号（跳过 `|`/`>` 块标量）
    let inSingle = false;
    let inDouble = false;
    let escaped = false;
    for (let j = 0; j < raw.length; j++) {
      const ch = raw[j];
      if (!inSingle && !inDouble && ch === '#') {
        if (j === 0 || /\s/.test(raw[j - 1])) break;
      }
      if (inDouble) {
        if (escaped) escaped = false;
        else if (ch === '\\') escaped = true;
        else if (ch === '"') inDouble = false;
      } else if (inSingle) {
        if (ch === "'") inSingle = false;
      } else if (ch === '"') {
        inDouble = true;
      } else if (ch === "'") {
        inSingle = true;
      }
    }
    if (inSingle || inDouble) {
      issues.push({
        rule: 'check-yaml',
        file,
        line: lineNo,
        severity: 'error',
        message: 'YAML 引号未闭合',
      });
    }

    if (/:[ \t]*[|>][+-]?\d*(?:[ \t]*#.*)?$/.test(raw)) {
      blockScalarIndent = indent;
    }

    // 检查非法裸冒号结构（排除 list 项、flow 映射、带自定义 `!tag` 的值及 URL）
    const withoutTag = trimmed.replace(/^![A-Za-z0-9_.-]+\s+/, '');
    if (
      !withoutTag.startsWith('-') &&
      !withoutTag.startsWith('{') &&
      !withoutTag.startsWith('[') &&
      !withoutTag.startsWith('}') &&
      !withoutTag.startsWith(']') &&
      !withoutTag.includes(':')
    ) {
      issues.push({
        rule: 'check-yaml',
        file,
        line: lineNo,
        severity: 'error',
        message: 'YAML 键值对缺少冒号分隔符',
      });
    }
  }
  return issues;
}

/** 校验 Conventional Commit 标题 */
export function checkCommitTitle(title: string): PrecommitIssue | null {
  const clean = title.trim();
  if (!CONVENTIONAL_COMMIT_RE.test(clean)) {
    return {
      rule: 'conventional-commit',
      file: '<commit-msg>',
      severity: 'error',
      message: `Commit 标题不符合 Conventional Commit 规范: "${clean}"（期望如 feat(core): add ...）`,
    };
  }
  return null;
}

/** 校验 Git 分支名前缀 */
export function checkBranchName(branch: string): PrecommitIssue | null {
  const clean = branch.trim();
  if (!BRANCH_NAME_RE.test(clean)) {
    return {
      rule: 'branch-name',
      file: '<branch>',
      severity: 'error',
      message: `分支名不符合规范: "${clean}"（允许 main/develop 或 feat|fix|docs|refactor|test|chore|ci|perf|release|hotfix/...）`,
    };
  }
  return null;
}

/**
 * 对一组拟提交文件执行完整的 Pre-commit 静态检查
 */
export async function runPrecommitChecks(
  files: Record<string, string | Uint8Array>,
  options: PrecommitCheckOptions = {}
): Promise<PrecommitCheckResult> {
  const maxFileBytes = options.maxFileBytes ?? 1024 * 1024;
  const issues: PrecommitIssue[] = [];
  const formattedFiles: Record<string, string> = {};
  const lowerPathMap = new Map<string, string>();

  if (options.commitTitle !== undefined) {
    const issue = checkCommitTitle(options.commitTitle);
    if (issue) issues.push(issue);
  }
  if (options.branchName !== undefined) {
    const issue = checkBranchName(options.branchName);
    if (issue) issues.push(issue);
  }

  for (const [rawPath, content] of Object.entries(files)) {
    const file = normalizePosixPath(rawPath);

    // 显式拦截 build/ 产物提交
    if (file.startsWith('build/')) {
      issues.push({
        rule: 'build-artifact',
        file,
        severity: 'error',
        message: '禁止提交 build/ 构建产物目录文件',
      });
      continue;
    }

    if (EXCLUDED_RE.test(file)) continue;

    // 大小写冲突检查
    const lower = file.toLowerCase();
    const prev = lowerPathMap.get(lower);
    if (prev && prev !== file) {
      issues.push({
        rule: 'check-case-conflict',
        file,
        severity: 'error',
        message: `检测到文件名大小写冲突：${prev} 与 ${file}`,
      });
    } else {
      lowerPathMap.set(lower, file);
    }

    // 大文件检查 (>1024KB)
    const bytes = toBytes(content);
    if (bytes.byteLength > maxFileBytes) {
      issues.push({
        rule: 'check-added-large-files',
        file,
        severity: 'error',
        message: `文件体积超限：${(bytes.byteLength / 1024).toFixed(1)}KB > ${(maxFileBytes / 1024).toFixed(0)}KB`,
      });
      continue;
    }

    if (BINARY_EXT_RE.test(file)) continue;

    const text = toText(content);

    // 行尾检查：强制 LF（拦截 CRLF / CR）
    if (text.includes('\r')) {
      issues.push({
        rule: 'mixed-line-ending',
        file,
        severity: 'error',
        message: '检测到 CRLF/CR 行尾，请统一为 LF (\\n)',
      });
    }

    // EOF 换行检查
    if (text.length > 0 && !text.endsWith('\n')) {
      issues.push({
        rule: 'end-of-file-fixer',
        file,
        severity: 'error',
        message: '文件末尾缺少换行符 (LF)',
      });
    }

    // 逐行检查：行尾空格 & Git 冲突标记
    const normalizedLines = text.replace(/\r\n/g, '\n').split('\n');
    for (let i = 0; i < normalizedLines.length; i++) {
      const line = normalizedLines[i];
      const lineNo = i + 1;
      if (/[ \t]+$/.test(line)) {
        issues.push({
          rule: 'trailing-whitespace',
          file,
          line: lineNo,
          severity: 'error',
          message: '检测到行尾多余空白字符',
        });
      }
      if (MERGE_CONFLICT_RE.test(line)) {
        issues.push({
          rule: 'check-merge-conflict',
          file,
          line: lineNo,
          severity: 'error',
          message: `检测到未解决的 Git 合并冲突标记: "${line.slice(0, 16)}"`,
        });
      }
    }

    // YAML 语法检查
    if (YAML_EXT_RE.test(file)) {
      issues.push(...validateBasicYaml(text.replace(/\r\n/g, '\n'), file));
    }

    // 可选 clang-format 校验
    if (options.clangFormat && C_CPP_EXT_RE.test(file)) {
      const formatted = await options.clangFormat(text, file);
      if (formatted !== text) {
        formattedFiles[file] = formatted;
        issues.push({
          rule: 'clang-format',
          file,
          severity: 'warning',
          message: 'C/C++ 文件格式与 clang-format 不一致',
        });
      }
    }
  }

  return {
    passed: !issues.some((i) => i.severity === 'error'),
    issues,
    formattedFiles,
  };
}
