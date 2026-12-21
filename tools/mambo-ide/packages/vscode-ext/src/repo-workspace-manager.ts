// SPDX-License-Identifier: Apache-2.0
/**
 * 开放式多仓库工作区管理器（无框架拓扑限制）
 *
 * 支持：
 * - 独立兵种仓（T2 Application 拓扑）、Fork Mambo 仓、任意多模块驱动仓；
 * - 零后端直连 GitHub REST API（公开仓 raw 免限流 + 私有仓 SecretStorage PAT）；
 * - 解析 `west.yml`（remotes / projects / self.west-commands）并与当前预编译 SDK 版本比对；
 * - 按最长 `mountPrefix` 自动路由 `git status` / `git diff` / `gh pr create` 并剥离路径前缀。
 */

import type { MamboFsProvider } from './mambo-fs-provider';
import type { SdkMetadataSnapshot } from './types';

export interface ParsedWestRemote {
  name: string;
  urlBase: string;
}

export interface ParsedWestProject {
  name: string;
  remote?: string;
  url?: string;
  revision?: string;
  path?: string;
  importFlag?: boolean;
}

export interface ParsedWestManifest {
  selfWestCommands?: string;
  selfPath?: string;
  remotes: ParsedWestRemote[];
  projects: ParsedWestProject[];
}

export interface MountedRepoInfo {
  id: string;
  repo: string;
  ref: string;
  mountPrefix: string;
  defaultBranch: string;
  isPrivate: boolean;
  fileCount: number;
  westManifest?: ParsedWestManifest;
  source: 'github' | 'local-folder' | 'seed';
}

export interface ImportRepoOptions {
  repoSpec: string;
  ref?: string;
  mountPrefix?: string;
  token?: string;
  fs: MamboFsProvider;
  onProgress?: (msg: string) => void;
  maxFiles?: number;
}

export interface ImportRepoResult {
  ok: boolean;
  info?: MountedRepoInfo;
  detectedApps: string[];
  message: string;
  needsAuth?: boolean;
}

export interface SdkRevisionComparison {
  aligned: boolean;
  notes: string[];
  mamboMismatch?: { expected: string; actual: string | null };
  zephyrMismatch?: { expected: string; actual: string | null };
}

export interface RepoDirtyRoute {
  repo: string;
  baseBranch: string;
  mountPrefix: string;
  files: Array<{ workspacePath: string; repoRelativePath: string; status: 'added' | 'modified' | 'deleted' }>;
}

const SKIP_SEGMENTS = new Set(['.git', 'node_modules', 'build', 'dist', '__pycache__']);
const MAX_SINGLE_FILE_BYTES = 1024 * 1024;
const BINARY_EXT_RE = /\.(png|jpe?g|gif|webp|ico|bmp|pdf|zip|tar|gz|xz|7z|wasm|elf|bin|hex|a|o|obj|pyc|so|dll|exe|mp4|wav|ttf|woff2?)$/i;

export function parseRepoSpec(
  rawSpec: string,
  explicitRef?: string
): { owner: string; name: string; repo: string; ref?: string } | null {
  const trimmed = rawSpec.trim();
  if (!trimmed) return null;

  // https://github.com/owner/repo(.git)?(/tree/ref)?
  const urlMatch = trimmed.match(
    /^https?:\/\/github\.com\/([^/\s]+)\/([^/\s#?]+?)(?:\.git)?(?:\/tree\/([^/\s#?]+))?\/?$/i
  );
  if (urlMatch) {
    const owner = urlMatch[1];
    const name = urlMatch[2];
    return {
      owner,
      name,
      repo: `${owner}/${name}`,
      ref: explicitRef?.trim() || urlMatch[3] || undefined,
    };
  }

  // owner/repo(@ref)?
  const shortMatch = trimmed.match(/^([A-Za-z0-9._-]+)\/([A-Za-z0-9._-]+?)(?:\.git)?(?:@([^\s]+))?$/);
  if (shortMatch) {
    const owner = shortMatch[1];
    const name = shortMatch[2];
    return {
      owner,
      name,
      repo: `${owner}/${name}`,
      ref: explicitRef?.trim() || shortMatch[3] || undefined,
    };
  }

  return null;
}

/**
 * 轻量解析 Zephyr `west.yml`（不引入重型 YAML 依赖，覆盖最常见的 manifest 结构）。
 */
export function parseWestYml(yamlText: string): ParsedWestManifest {
  const remotes: ParsedWestRemote[] = [];
  const projects: ParsedWestProject[] = [];
  let selfWestCommands: string | undefined;
  let selfPath: string | undefined;

  const lines = yamlText.replace(/\r\n/g, '\n').split('\n');
  let section: 'none' | 'self' | 'remotes' | 'projects' = 'none';
  let sectionIndent = -1;
  let currentRemote: ParsedWestRemote | null = null;
  let currentProject: ParsedWestProject | null = null;

  const flushRemote = () => {
    if (currentRemote && currentRemote.name) {
      remotes.push(currentRemote);
    }
    currentRemote = null;
  };
  const flushProject = () => {
    if (currentProject && currentProject.name) {
      projects.push(currentProject);
    }
    currentProject = null;
  };

  for (const rawLine of lines) {
    const withoutComment = rawLine.replace(/\s+#.*$/, '').replace(/^#.*$/, '');
    if (!withoutComment.trim()) continue;
    const indent = withoutComment.search(/\S/);
    const trimmed = withoutComment.trim();

    if (/^self\s*:/.test(trimmed)) {
      flushRemote();
      flushProject();
      section = 'self';
      sectionIndent = indent;
      continue;
    }
    if (/^remotes\s*:/.test(trimmed)) {
      flushRemote();
      flushProject();
      section = 'remotes';
      sectionIndent = indent;
      continue;
    }
    if (/^projects\s*:/.test(trimmed)) {
      flushRemote();
      flushProject();
      section = 'projects';
      sectionIndent = indent;
      continue;
    }
    if (indent <= sectionIndent && !trimmed.startsWith('-')) {
      flushRemote();
      flushProject();
      section = 'none';
      sectionIndent = -1;
      continue;
    }

    const unquote = (v: string) => v.trim().replace(/^['"]|['"]$/g, '');

    if (section === 'self') {
      const mCmd = trimmed.match(/^west-commands\s*:\s*(.+)$/);
      if (mCmd) selfWestCommands = unquote(mCmd[1]);
      const mPath = trimmed.match(/^path\s*:\s*(.+)$/);
      if (mPath) selfPath = unquote(mPath[1]);
      continue;
    }

    if (section === 'remotes') {
      const mStart = trimmed.match(/^-\s*name\s*:\s*(.+)$/);
      if (mStart) {
        flushRemote();
        currentRemote = { name: unquote(mStart[1]), urlBase: '' };
        continue;
      }
      if (currentRemote) {
        const mUrl = trimmed.match(/^url-base\s*:\s*(.+)$/);
        if (mUrl) currentRemote.urlBase = unquote(mUrl[1]);
      }
      continue;
    }

    if (section === 'projects') {
      const mStart = trimmed.match(/^-\s*name\s*:\s*(.+)$/);
      if (mStart) {
        flushProject();
        currentProject = { name: unquote(mStart[1]) };
        continue;
      }
      if (currentProject) {
        const mRemote = trimmed.match(/^remote\s*:\s*(.+)$/);
        if (mRemote) currentProject.remote = unquote(mRemote[1]);
        const mUrl = trimmed.match(/^url\s*:\s*(.+)$/);
        if (mUrl) currentProject.url = unquote(mUrl[1]);
        const mRev = trimmed.match(/^revision\s*:\s*(.+)$/);
        if (mRev) currentProject.revision = unquote(mRev[1]);
        const mPath = trimmed.match(/^path\s*:\s*(.+)$/);
        if (mPath) currentProject.path = unquote(mPath[1]);
        const mImport = trimmed.match(/^import\s*:\s*(true|false)?$/);
        if (mImport) currentProject.importFlag = mImport[1] !== 'false';
      }
    }
  }
  flushRemote();
  flushProject();

  return { selfWestCommands, selfPath, remotes, projects };
}

export function resolveProjectGitHubUrl(
  project: ParsedWestProject,
  remotes: readonly ParsedWestRemote[]
): string | null {
  if (project.url) return project.url;
  const remote = remotes.find((r) => r.name === project.remote);
  if (remote && remote.urlBase) {
    return `${remote.urlBase.replace(/\/+$/, '')}/${project.name}`;
  }
  return null;
}

export function compareWestManifestWithSdk(
  manifest: ParsedWestManifest | undefined,
  sdkMeta: SdkMetadataSnapshot | undefined
): SdkRevisionComparison {
  if (!manifest || !sdkMeta) {
    return { aligned: true, notes: [] };
  }
  const notes: string[] = [];
  let mamboMismatch: SdkRevisionComparison['mamboMismatch'];
  let zephyrMismatch: SdkRevisionComparison['zephyrMismatch'];

  const sameCommit = (expected: string, actual: string | null | undefined): boolean => {
    if (!actual) return false;
    const e = expected.toLowerCase();
    const a = actual.toLowerCase();
    return a === e || a.startsWith(e) || e.startsWith(a);
  };

  for (const proj of manifest.projects) {
    const rev = proj.revision?.trim();
    if (!rev) continue;
    const lower = proj.name.toLowerCase();
    if (lower === 'mambo' && sdkMeta.mamboCommit && !sameCommit(rev, sdkMeta.mamboCommit)) {
      mamboMismatch = { expected: rev, actual: sdkMeta.mamboCommit };
      notes.push(
        `[版本差异] west.yml 指定 mambo=${rev.slice(0, 12)}，当前预编译 SDK 基于 ${sdkMeta.mamboCommit.slice(0, 12)}（可执行 \`west update --project mambo\` 拉取覆盖源码）。`
      );
    }
    if (lower === 'zephyr' && sdkMeta.zephyrCommit && !sameCommit(rev, sdkMeta.zephyrCommit)) {
      zephyrMismatch = { expected: rev, actual: sdkMeta.zephyrCommit };
      notes.push(
        `[版本差异] west.yml 指定 zephyr=${rev.slice(0, 12)}，当前预编译 SDK 基于 ${sdkMeta.zephyrCommit.slice(0, 12)}。`
      );
    }
  }

  return {
    aligned: notes.length === 0,
    notes,
    mamboMismatch,
    zephyrMismatch,
  };
}

function shouldSkipPath(repoPath: string): boolean {
  const parts = repoPath.replace(/\\/g, '/').split('/');
  if (parts.some((p) => SKIP_SEGMENTS.has(p))) return true;
  if (BINARY_EXT_RE.test(repoPath)) return true;
  return false;
}

function decodeGitHubBase64(b64: string): string {
  const clean = b64.replace(/\s+/g, '');
  if (typeof globalThis.atob === 'function') {
    const bin = globalThis.atob(clean);
    const bytes = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
    return new TextDecoder().decode(bytes);
  }
  return Buffer.from(clean, 'base64').toString('utf8');
}

/**
 * 零后端直调 GitHub API 拉取任意公开或私有仓库并挂载到 `mambo-fs:`
 */
export async function importGitHubRepo(options: ImportRepoOptions): Promise<ImportRepoResult> {
  const parsed = parseRepoSpec(options.repoSpec, options.ref);
  if (!parsed) {
    return {
      ok: false,
      detectedApps: [],
      message: `无法解析仓库地址: ${options.repoSpec}（支持 owner/repo、owner/repo@ref 或 https://github.com/owner/repo）`,
    };
  }

  const headers: Record<string, string> = {
    Accept: 'application/vnd.github+json',
    'X-GitHub-Api-Version': '2022-11-28',
  };
  if (options.token) {
    headers.Authorization = `Bearer ${options.token}`;
  }

  const repoApiUrl = `https://api.github.com/repos/${parsed.owner}/${parsed.name}`;
  const repoResp = await fetch(repoApiUrl, { headers });
  if (repoResp.status === 401 || repoResp.status === 404) {
    if (!options.token) {
      return {
        ok: false,
        detectedApps: [],
        needsAuth: true,
        message: `无法访问仓库 ${parsed.repo} (HTTP ${repoResp.status})。若是实验室私有仓库，请点击侧边栏「GitHub 登录」或运行 \`gh auth login\` 按向导配置勾选 repo 权限的 PAT 后重试。`,
      };
    }
    return {
      ok: false,
      detectedApps: [],
      message: `访问仓库 ${parsed.repo} 失败: HTTP ${repoResp.status}（请检查仓库名或 PAT 权限）`,
    };
  }
  if (!repoResp.ok) {
    return {
      ok: false,
      detectedApps: [],
      message: `读取仓库元数据失败: HTTP ${repoResp.status}`,
    };
  }

  const repoMeta = (await repoResp.json()) as {
    default_branch?: string;
    private?: boolean;
    full_name?: string;
  };
  const defaultBranch = repoMeta.default_branch || 'main';
  const targetRef = parsed.ref || defaultBranch;
  const isPrivate = Boolean(repoMeta.private);

  const treeUrl = `https://api.github.com/repos/${parsed.owner}/${parsed.name}/git/trees/${encodeURIComponent(targetRef)}?recursive=1`;
  const treeResp = await fetch(treeUrl, { headers });
  if (!treeResp.ok) {
    return {
      ok: false,
      detectedApps: [],
      message: `读取文件树 (${targetRef}) 失败: HTTP ${treeResp.status}`,
    };
  }
  const treeData = (await treeResp.json()) as {
    tree?: Array<{ path: string; type: string; size?: number; sha?: string }>;
    truncated?: boolean;
  };

  const blobs = (treeData.tree ?? []).filter(
    (entry) =>
      entry.type === 'blob' &&
      !shouldSkipPath(entry.path) &&
      (entry.size === undefined || entry.size <= MAX_SINGLE_FILE_BYTES)
  );
  const maxFiles = options.maxFiles ?? 400;
  const selectedBlobs = blobs.slice(0, maxFiles);
  if (blobs.length > maxFiles) {
    options.onProgress?.(`[west import] 仓库包含 ${blobs.length} 个文本文件，本次截取前 ${maxFiles} 个关键源码。`);
  }

  const mountPrefix = (options.mountPrefix ?? `apps/${parsed.name}`)
    .replace(/\\/g, '/')
    .replace(/^\/+|\/+$/g, '');

  const fetchedEntries: Record<string, string> = {};
  const batchSize = 12;
  let loadedCount = 0;

  for (let i = 0; i < selectedBlobs.length; i += batchSize) {
    const batch = selectedBlobs.slice(i, i + batchSize);
    await Promise.all(
      batch.map(async (blob) => {
        try {
          let content: string | null = null;
          if (!isPrivate) {
            const rawUrl = `https://raw.githubusercontent.com/${parsed.owner}/${parsed.name}/${encodeURIComponent(targetRef)}/${blob.path
              .split('/')
              .map(encodeURIComponent)
              .join('/')}`;
            const rawResp = await fetch(rawUrl);
            if (rawResp.ok) {
              content = await rawResp.text();
            }
          }
          if (content === null && options.token) {
            const contentUrl = `https://api.github.com/repos/${parsed.owner}/${parsed.name}/contents/${blob.path
              .split('/')
              .map(encodeURIComponent)
              .join('/')}?ref=${encodeURIComponent(targetRef)}`;
            const cResp = await fetch(contentUrl, { headers });
            if (cResp.ok) {
              const cJson = (await cResp.json()) as { content?: string; encoding?: string };
              if (cJson.content && cJson.encoding === 'base64') {
                content = decodeGitHubBase64(cJson.content);
              }
            }
          }
          if (content !== null) {
            const destPath = mountPrefix ? `${mountPrefix}/${blob.path}` : blob.path;
            fetchedEntries[destPath] = content;
            loadedCount++;
          }
        } catch {
          // 跳过单个瞬时失败文件，尽量保留完整仓
        }
      })
    );
  }

  await options.fs.writeReadonlyReferenceFiles(fetchedEntries);

  const westYmlKey = mountPrefix ? `${mountPrefix}/west.yml` : 'west.yml';
  const westManifest = fetchedEntries[westYmlKey] ? parseWestYml(fetchedEntries[westYmlKey]) : undefined;

  // 检测新挂载目录下的所有可编译 App
  const detectedApps: string[] = [];
  for (const [p, text] of Object.entries(fetchedEntries)) {
    if (p !== 'CMakeLists.txt' && !p.endsWith('/CMakeLists.txt')) continue;
    const looksLikeApp =
      /find_package\s*\(\s*Zephyr/i.test(text) ||
      /\bproject\s*\(/i.test(text) ||
      /target_sources\s*\(\s*app\b/i.test(text);
    if (!looksLikeApp) continue;
    const dir = p === 'CMakeLists.txt' ? '.' : p.slice(0, -'/CMakeLists.txt'.length);
    detectedApps.push(dir);
  }
  detectedApps.sort();

  const info: MountedRepoInfo = {
    id: `${parsed.repo}@${targetRef}`,
    repo: repoMeta.full_name || parsed.repo,
    ref: targetRef,
    mountPrefix,
    defaultBranch,
    isPrivate,
    fileCount: loadedCount,
    westManifest,
    source: 'github',
  };

  return {
    ok: true,
    info,
    detectedApps,
    message: `已导入 ${info.repo}@${targetRef} -> /${mountPrefix || ''} (${loadedCount} 个文件, 发现 ${detectedApps.length} 个应用)`,
  };
}

export interface NewAppScaffoldOptions {
  appName: string;
  board?: string;
  repoFullName?: string;
  description?: string;
}

export interface CreateGitHubAppRepoOptions {
  repoName: string;
  description?: string;
  isPrivate: boolean;
  token: string;
  files: Record<string, string>;
  commitMessage?: string;
  fetchFn?: typeof fetch;
  retryDelayMs?: number;
}

export interface CreateGitHubAppRepoResult {
  ok: boolean;
  repo?: string;
  htmlUrl?: string;
  defaultBranch?: string;
  isPrivate?: boolean;
  statusCode?: number;
  message: string;
}

const VALID_APP_NAME_RE = /^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$/;

export function validateNewAppName(raw: string): string | undefined {
  const name = raw.trim();
  if (!name) return '请输入应用名称（例如 my_infantry 或 gimbal_demo）';
  if (!VALID_APP_NAME_RE.test(name)) {
    return '应用名仅支持字母、数字、下划线、连字符和点，且须以字母或数字开头';
  }
  if (name === '.' || name === '..' || name.includes('..')) {
    return '应用名不能包含路径穿越符号 (..)';
  }
  return undefined;
}

/**
 * 生成开箱即可 `west build` 与通过 `pre-commit` 检查的标准 Mambo 独立 App 六件套。
 */
export function buildNewAppScaffoldFiles(opts: NewAppScaffoldOptions): Record<string, string> {
  const appName = opts.appName.trim();
  const cmakeProj = appName.replace(/[^A-Za-z0-9_]/g, '_') || 'mambo_app';
  const board = opts.board || 'robomaster_board_c';
  const desc = (opts.description || `Mambo Zephyr robotics application (${appName})`).trim();
  const shareUrl = opts.repoFullName
    ? `https://ttwards.github.io/mambo/?repo=${opts.repoFullName}&board=${board}`
    : `https://ttwards.github.io/mambo/?app=apps/${appName}&board=${board}`;

  return {
    'CMakeLists.txt': [
      '# SPDX-License-Identifier: Apache-2.0',
      'cmake_minimum_required(VERSION 3.20.0)',
      '',
      'find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})',
      `project(${cmakeProj})`,
      '',
      'target_sources(app PRIVATE src/main.c)',
      '',
    ].join('\n'),
    'prj.conf': [
      '# SPDX-License-Identifier: Apache-2.0',
      '# 基础配置',
      'CONFIG_MAIN_THREAD_PRIORITY=7',
      'CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=2048',
      '',
      '# 电机驱动与 CAN 总线支持',
      'CONFIG_MOTOR=y',
      'CONFIG_CAN=y',
      'CONFIG_CAN_INIT_PRIORITY=80',
      '',
      '# PID 控制器支持',
      'CONFIG_PID=y',
      '',
    ].join('\n'),
    'app.overlay': [
      '/* SPDX-License-Identifier: Apache-2.0 */',
      '',
      '/ {',
      '};',
      '',
    ].join('\n'),
    'src/main.c': [
      '/* SPDX-License-Identifier: Apache-2.0 */',
      '',
      '#include <zephyr/kernel.h>',
      '',
      'static volatile uint32_t g_loop_cnt = 0;',
      '',
      'int main(void)',
      '{',
      '\twhile (1) {',
      '\t\tg_loop_cnt++;',
      '\t\tk_msleep(2);',
      '\t}',
      '\treturn 0;',
      '}',
      '',
    ].join('\n'),
    'west.yml': [
      '# SPDX-License-Identifier: Apache-2.0',
      'manifest:',
      '  remotes:',
      '    - name: mambo',
      '      url-base: https://github.com/ttwards',
      '  projects:',
      '    - name: mambo',
      '      remote: mambo',
      '      revision: master',
      '      import: true',
      '',
    ].join('\n'),
    'README.md': [
      `# ${appName}`,
      '',
      desc,
      '',
      '## 在 Mambo Web IDE 中打开',
      '',
      `点击直达链接即可零安装编译、烧录与调试（默认板卡 \`${board}\`）：`,
      '',
      `${shareUrl}`,
      '',
      '## 构建命令',
      '',
      '```shell',
      `west build -b ${board} apps/${appName}`,
      '```',
      '',
    ].join('\n'),
  };
}

/**
 * 零后端直调 GitHub REST API 自动新建仓库并原子推送初始 App 文件：
 * POST /user/repos (auto_init: true) -> GET ref -> GET commit -> POST tree -> POST commit -> PATCH ref
 */
export async function createGitHubAppRepo(
  options: CreateGitHubAppRepoOptions
): Promise<CreateGitHubAppRepoResult> {
  const fetchFn = options.fetchFn ?? globalThis.fetch;
  const repoName = options.repoName.trim();
  const nameErr = validateNewAppName(repoName);
  if (nameErr) {
    return { ok: false, message: nameErr };
  }
  const token = options.token.trim();
  if (!token) {
    return { ok: false, message: '缺少 GitHub Token，请先登录 GitHub。' };
  }

  const headers: Record<string, string> = {
    Authorization: `Bearer ${token}`,
    Accept: 'application/vnd.github+json',
    'X-GitHub-Api-Version': '2022-11-28',
    'Content-Type': 'application/json',
  };

  // 1. 创建 GitHub 仓库（auto_init=true 以立即可用默认分支，避免空仓 Git Data API 返回 409）
  const createResp = await fetchFn('https://api.github.com/user/repos', {
    method: 'POST',
    headers,
    body: JSON.stringify({
      name: repoName,
      description: options.description || `Mambo Zephyr robotics application (${repoName})`,
      private: Boolean(options.isPrivate),
      auto_init: true,
    }),
  });

  if (createResp.status === 401) {
    return {
      ok: false,
      statusCode: 401,
      message: 'GitHub Token 无效或已过期 (HTTP 401)，请重新登录 GitHub 后重试。',
    };
  }
  if (createResp.status === 403) {
    const scopeHint = options.isPrivate ? 'repo（私有仓）' : 'public_repo（公开仓）';
    return {
      ok: false,
      statusCode: 403,
      message: `GitHub 拒绝建仓 (HTTP 403)：当前 Token 缺少创建仓库权限。请使用勾选 ${scopeHint} 的 Classic PAT（Fine-grained PAT 不支持通过 API 自动新建仓库）。`,
    };
  }
  if (createResp.status === 422) {
    return {
      ok: false,
      statusCode: 422,
      message: `无法创建仓库 "${repoName}" (HTTP 422)：同名仓库可能已存在，请更换仓库名或直接用「导入外部仓库」挂载。`,
    };
  }
  if (!createResp.ok) {
    return {
      ok: false,
      statusCode: createResp.status,
      message: `创建 GitHub 仓库失败: HTTP ${createResp.status}`,
    };
  }

  const repoMeta = (await createResp.json()) as {
    full_name?: string;
    html_url?: string;
    default_branch?: string;
    private?: boolean;
  };
  const fullName = repoMeta.full_name;
  const htmlUrl = repoMeta.html_url || (fullName ? `https://github.com/${fullName}` : undefined);
  const defaultBranch = repoMeta.default_branch || 'main';
  if (!fullName) {
    return { ok: false, message: 'GitHub 创建仓库成功但未返回 full_name。' };
  }

  // 2. 读取刚初始化的默认分支引用（GitHub 新仓偶发 100~300ms 同步延迟，做轻量重试）
  const delayMs = options.retryDelayMs ?? 350;
  let baseCommitSha = '';
  for (let attempt = 0; attempt < 4; attempt++) {
    const refResp = await fetchFn(
      `https://api.github.com/repos/${fullName}/git/ref/heads/${encodeURIComponent(defaultBranch)}`,
      { headers }
    );
    if (refResp.ok) {
      const refData = (await refResp.json()) as { object?: { sha?: string } };
      if (refData.object?.sha) {
        baseCommitSha = refData.object.sha;
        break;
      }
    }
    if (attempt < 3 && delayMs > 0) {
      await new Promise((resolve) => setTimeout(resolve, delayMs));
    }
  }
  if (!baseCommitSha) {
    return {
      ok: false,
      repo: fullName,
      htmlUrl,
      defaultBranch,
      isPrivate: Boolean(repoMeta.private),
      message: `仓库 ${fullName} 已创建，但读取初始分支 ${defaultBranch} 超时，请稍后手动推送或重新导入。`,
    };
  }

  const commitResp = await fetchFn(
    `https://api.github.com/repos/${fullName}/git/commits/${baseCommitSha}`,
    { headers }
  );
  if (!commitResp.ok) {
    return {
      ok: false,
      repo: fullName,
      htmlUrl,
      defaultBranch,
      isPrivate: Boolean(repoMeta.private),
      message: `仓库 ${fullName} 已创建，但读取基线提交失败 (HTTP ${commitResp.status})。`,
    };
  }
  const baseCommit = (await commitResp.json()) as { tree?: { sha?: string } };
  const baseTreeSha = baseCommit.tree?.sha;

  // 3. 原子创建 Git Tree（一次性推送全部模板文件）
  const treeItems = Object.entries(options.files).map(([filePath, content]) => ({
    path: filePath.replace(/\\/g, '/').replace(/^\/+/, ''),
    mode: '100644',
    type: 'blob',
    content,
  }));
  const treeResp = await fetchFn(`https://api.github.com/repos/${fullName}/git/trees`, {
    method: 'POST',
    headers,
    body: JSON.stringify({
      ...(baseTreeSha ? { base_tree: baseTreeSha } : {}),
      tree: treeItems,
    }),
  });
  if (!treeResp.ok) {
    return {
      ok: false,
      repo: fullName,
      htmlUrl,
      defaultBranch,
      isPrivate: Boolean(repoMeta.private),
      message: `仓库 ${fullName} 已创建，但写入初始文件树失败 (HTTP ${treeResp.status})。`,
    };
  }
  const treeData = (await treeResp.json()) as { sha?: string };
  if (!treeData.sha) {
    return { ok: false, repo: fullName, htmlUrl, message: 'GitHub 未返回新建 Tree SHA。' };
  }

  // 4. 创建初始提交并更新默认分支指针
  const newCommitResp = await fetchFn(`https://api.github.com/repos/${fullName}/git/commits`, {
    method: 'POST',
    headers,
    body: JSON.stringify({
      message: options.commitMessage || `chore: scaffold Mambo app ${repoName}`,
      tree: treeData.sha,
      parents: [baseCommitSha],
    }),
  });
  if (!newCommitResp.ok) {
    return {
      ok: false,
      repo: fullName,
      htmlUrl,
      defaultBranch,
      isPrivate: Boolean(repoMeta.private),
      message: `仓库 ${fullName} 已创建，但创建初始 Commit 失败 (HTTP ${newCommitResp.status})。`,
    };
  }
  const newCommit = (await newCommitResp.json()) as { sha?: string };
  if (!newCommit.sha) {
    return { ok: false, repo: fullName, htmlUrl, message: 'GitHub 未返回新建 Commit SHA。' };
  }

  const updateRefResp = await fetchFn(
    `https://api.github.com/repos/${fullName}/git/refs/heads/${encodeURIComponent(defaultBranch)}`,
    {
      method: 'PATCH',
      headers,
      body: JSON.stringify({ sha: newCommit.sha, force: false }),
    }
  );
  if (!updateRefResp.ok) {
    return {
      ok: false,
      repo: fullName,
      htmlUrl,
      defaultBranch,
      isPrivate: Boolean(repoMeta.private),
      message: `仓库 ${fullName} 已创建，但更新分支 ${defaultBranch} 失败 (HTTP ${updateRefResp.status})。`,
    };
  }

  return {
    ok: true,
    repo: fullName,
    htmlUrl,
    defaultBranch,
    isPrivate: Boolean(repoMeta.private),
    message: `已创建 GitHub ${repoMeta.private ? '私有' : '公开'}仓库 ${fullName} 并初始化 Mambo App 模板。`,
  };
}

export class RepoWorkspaceManager {
  private readonly mounted = new Map<string, MountedRepoInfo>();

  registerRepo(info: MountedRepoInfo): void {
    this.mounted.set(info.mountPrefix || '.', info);
  }

  getMountedRepos(): MountedRepoInfo[] {
    return Array.from(this.mounted.values()).sort((a, b) => a.mountPrefix.localeCompare(b.mountPrefix));
  }

  findRepoForPath(workspacePath: string): MountedRepoInfo | undefined {
    const norm = workspacePath.replace(/\\/g, '/').replace(/^\/+/, '');
    let best: MountedRepoInfo | undefined;
    for (const info of this.mounted.values()) {
      const p = info.mountPrefix;
      if (!p) {
        if (!best) best = info;
        continue;
      }
      if (norm === p || norm.startsWith(`${p}/`)) {
        if (!best || p.length > best.mountPrefix.length) {
          best = info;
        }
      }
    }
    return best;
  }

  /**
   * 按最长 `mountPrefix` 将脏文件分组到各自对应的仓库，并剥离前缀用于直提 PR。
   */
  resolveRepoForDirtyFiles(
    dirtyFiles: Array<{ path: string; status: 'added' | 'modified' | 'deleted' }>,
    fallbackRepo: string,
    fallbackBase = 'master',
    preferredApp?: string
  ): RepoDirtyRoute[] {
    const groups = new Map<string, RepoDirtyRoute>();
    const preferredRepo = preferredApp ? this.findRepoForPath(preferredApp) : undefined;

    for (const item of dirtyFiles) {
      const matched = this.findRepoForPath(item.path) ?? preferredRepo;
      const repo = matched?.repo || fallbackRepo;
      const baseBranch = matched?.defaultBranch || fallbackBase;
      const mountPrefix = matched?.mountPrefix ?? '';
      const repoRelativePath =
        mountPrefix && item.path.startsWith(`${mountPrefix}/`)
          ? item.path.slice(mountPrefix.length + 1)
          : item.path;

      const key = `${repo}::${mountPrefix}`;
      let group = groups.get(key);
      if (!group) {
        group = { repo, baseBranch, mountPrefix, files: [] };
        groups.set(key, group);
      }
      group.files.push({
        workspacePath: item.path,
        repoRelativePath,
        status: item.status,
      });
    }

    return Array.from(groups.values());
  }

  /**
   * 将自定义 `west-commands.yml` 映射到仓库中的 Python 脚本路径（便于 `west which` 与按需 Pyodide 执行）。
   */
  parseWestCommandsYml(yamlText: string): Array<{ name: string; file: string; className?: string; help?: string }> {
    const out: Array<{ name: string; file: string; className?: string; help?: string }> = [];
    const lines = yamlText.replace(/\r\n/g, '\n').split('\n');
    let curFile = '';
    let curItem: { name: string; file: string; className?: string; help?: string } | null = null;
    const flush = () => {
      if (curItem && curItem.name && curItem.file) out.push(curItem);
      curItem = null;
    };
    const unquote = (s: string) => s.trim().replace(/^['"]|['"]$/g, '');
    for (const raw of lines) {
      const line = raw.replace(/\s+#.*$/, '').replace(/^#.*$/, '');
      if (!line.trim()) continue;
      const t = line.trim();
      const mFile = t.match(/^(?:-\s*)?file\s*:\s*(.+)$/);
      if (mFile) {
        flush();
        curFile = unquote(mFile[1]);
        continue;
      }
      const mName = t.match(/^-\s*name\s*:\s*(.+)$/);
      if (mName) {
        flush();
        curItem = { name: unquote(mName[1]), file: curFile };
        continue;
      }
      if (curItem) {
        const mCls = t.match(/^class\s*:\s*(.+)$/);
        if (mCls) curItem.className = unquote(mCls[1]);
        const mHelp = t.match(/^help\s*:\s*(.+)$/);
        if (mHelp) curItem.help = unquote(mHelp[1]);
      }
    }
    flush();
    return out;
  }
}
