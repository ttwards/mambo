// SPDX-License-Identifier: Apache-2.0
/**
 * Mambo IDE 统一 GitHub 认证与 PAT 预填引导模块（纯静态零后端方案 A）。
 *
 * 行为原则：
 * - 桌面版 VS Code (VSIX)：优先提供原生 `vscode.authentication.getSession('github', ...)` 一键 OAuth 登录；
 * - 自托管 Web IDE (GitHub Pages)：提供一键跳转预填权限的 GitHub PAT 创建页，引导生成后粘贴并立即通过
 *   `GET https://api.github.com/user` 校验身份与权限，仅加密保存于 VS Code `SecretStorage`；
 * - 所有需要 GitHub Token 的入口（`gh auth`、`gh pr create`、`west import`、DeepLink、侧边栏按钮）统一走此模块。
 */

import * as vscode from 'vscode';

export const GITHUB_TOKEN_SECRET_KEY = 'mambo.github.fineGrainedPat';
export const GITHUB_ACCOUNT_META_KEY = 'mambo.github.accountMeta.v1';

export type GitHubPatPreset = 'public-pr' | 'full-repo' | 'fine-grained';

export type GitHubTokenKind = 'classic-pat' | 'fine-grained-pat' | 'oauth' | 'unknown';

export type GitHubAuthSource = 'pat' | 'vscode-oauth';

export interface GitHubAccountMeta {
  login: string;
  name?: string;
  scopes: string[];
  tokenKind: GitHubTokenKind;
  verifiedAt: number;
}

export interface ResolvedGitHubAuth {
  token: string;
  source: GitHubAuthSource;
  tokenKind: GitHubTokenKind;
  login?: string;
  name?: string;
  scopes: string[];
}

export interface GitHubAuthStatus {
  loggedIn: boolean;
  source?: GitHubAuthSource;
  tokenKind?: GitHubTokenKind;
  login?: string;
  name?: string;
  scopes: string[];
}

export interface VerifyGitHubTokenResult {
  ok: boolean;
  login?: string;
  name?: string;
  scopes: string[];
  tokenKind: GitHubTokenKind;
  statusCode?: number;
  networkError?: boolean;
  message: string;
}

export type FetchLike = (
  input: string,
  init?: {
    method?: string;
    headers?: Record<string, string>;
  }
) => Promise<{
  ok: boolean;
  status: number;
  headers?: { get(name: string): string | null };
  json(): Promise<unknown>;
}>;

export function classifyGitHubToken(rawToken: string): GitHubTokenKind {
  const t = rawToken.trim();
  if (t.startsWith('ghp_')) return 'classic-pat';
  if (t.startsWith('github_pat_')) return 'fine-grained-pat';
  if (t.startsWith('gho_') || t.startsWith('ghu_') || t.startsWith('ghs_')) return 'oauth';
  return 'unknown';
}

export function buildGitHubPatCreateUrl(
  preset: GitHubPatPreset,
  options?: { note?: string; expiresInDays?: number }
): string {
  const note = (options?.note || 'Mambo Web IDE').trim();
  if (preset === 'public-pr') {
    const params = new URLSearchParams([
      ['description', note],
      ['scopes', 'public_repo'],
    ]);
    return `https://github.com/settings/tokens/new?${params.toString()}`;
  }
  if (preset === 'full-repo') {
    const params = new URLSearchParams([
      ['description', note],
      ['scopes', 'repo'],
    ]);
    return `https://github.com/settings/tokens/new?${params.toString()}`;
  }
  const expires = options?.expiresInDays && options.expiresInDays > 0 ? String(Math.round(options.expiresInDays)) : '90';
  const params = new URLSearchParams([
    ['name', note.slice(0, 40)],
    ['description', `${note} (Contents & Pull Requests)`],
    ['expires_in', expires],
    ['contents', 'write'],
    ['pull_requests', 'write'],
  ]);
  return `https://github.com/settings/personal-access-tokens/new?${params.toString()}`;
}

export function formatTokenKindLabel(kind: GitHubTokenKind | undefined): string {
  switch (kind) {
    case 'classic-pat':
      return 'Classic PAT';
    case 'fine-grained-pat':
      return 'Fine-grained PAT';
    case 'oauth':
      return 'VS Code OAuth';
    default:
      return 'PAT';
  }
}

export function isDesktopVsCodeHost(): boolean {
  const uiKind = vscode.env?.uiKind;
  const desktopVal = vscode.UIKind?.Desktop;
  if (typeof uiKind === 'number' && typeof desktopVal === 'number') {
    return uiKind === desktopVal;
  }
  return false;
}

export function hasVsCodeGitHubAuthApi(): boolean {
  return typeof vscode.authentication?.getSession === 'function';
}

export async function verifyGitHubToken(
  rawToken: string,
  fetchFn: FetchLike = globalThis.fetch as unknown as FetchLike
): Promise<VerifyGitHubTokenResult> {
  const token = rawToken.trim();
  const tokenKind = classifyGitHubToken(token);
  if (!token) {
    return {
      ok: false,
      scopes: [],
      tokenKind,
      message: 'Token 不能为空。',
    };
  }
  if (typeof fetchFn !== 'function') {
    return {
      ok: false,
      scopes: [],
      tokenKind,
      networkError: true,
      message: '当前运行环境不支持 fetch，无法在线校验 Token。',
    };
  }
  try {
    const resp = await fetchFn('https://api.github.com/user', {
      headers: {
        Authorization: `Bearer ${token}`,
        Accept: 'application/vnd.github+json',
        'X-GitHub-Api-Version': '2022-11-28',
      },
    });
    const rawScopes = resp.headers?.get('x-oauth-scopes') ?? resp.headers?.get('X-OAuth-Scopes') ?? '';
    const scopes = rawScopes
      .split(',')
      .map((s) => s.trim())
      .filter(Boolean);

    if (resp.status === 401) {
      return {
        ok: false,
        scopes,
        tokenKind,
        statusCode: 401,
        message: 'Token 无效或已过期 (HTTP 401)，请确认已完整复制新生成的 Token。',
      };
    }
    if (resp.status === 403) {
      return {
        ok: false,
        scopes,
        tokenKind,
        statusCode: 403,
        message: 'GitHub 拒绝访问 (HTTP 403)，请检查 Token 权限或 API 速率限制。',
      };
    }
    if (!resp.ok) {
      return {
        ok: false,
        scopes,
        tokenKind,
        statusCode: resp.status,
        message: `校验 GitHub Token 失败 (HTTP ${resp.status})。`,
      };
    }

    const data = (await resp.json()) as { login?: string; name?: string | null };
    const login = typeof data?.login === 'string' && data.login.trim() ? data.login.trim() : undefined;
    const name = typeof data?.name === 'string' && data.name.trim() ? data.name.trim() : undefined;
    if (!login) {
      return {
        ok: false,
        scopes,
        tokenKind,
        statusCode: resp.status,
        message: 'GitHub 返回了异常用户信息（缺少 login 字段）。',
      };
    }
    return {
      ok: true,
      login,
      name,
      scopes,
      tokenKind,
      statusCode: resp.status,
      message: `已验证 GitHub 账号 @${login}`,
    };
  } catch (err) {
    return {
      ok: false,
      scopes: [],
      tokenKind,
      networkError: true,
      message: `无法连接 api.github.com 校验 Token：${err instanceof Error ? err.message : String(err)}`,
    };
  }
}

export function validatePatInput(value: string): string | undefined {
  const trimmed = value.trim();
  if (!trimmed) return '请粘贴 GitHub Personal Access Token（如 ghp_... 或 github_pat_...）';
  if (/\s/.test(trimmed)) return 'Token 中不应包含空格或换行，请只粘贴令牌本身';
  if (/^https?:\/\//i.test(trimmed)) return '请粘贴生成后的 Token 字符串，而不是网页链接';
  if (trimmed.length < 20) return 'Token 长度过短，请确认已完整复制';
  return undefined;
}

export class GitHubAuthManager {
  constructor(
    private readonly context: vscode.ExtensionContext,
    private readonly onDidChange?: () => void,
    private readonly fetchFn?: FetchLike
  ) {}

  getStoredAccountMeta(): GitHubAccountMeta | undefined {
    const raw = this.context.globalState?.get<GitHubAccountMeta>(GITHUB_ACCOUNT_META_KEY);
    if (!raw || typeof raw !== 'object' || typeof raw.login !== 'string' || !raw.login.trim()) {
      return undefined;
    }
    return {
      login: raw.login.trim(),
      name: typeof raw.name === 'string' ? raw.name : undefined,
      scopes: Array.isArray(raw.scopes) ? raw.scopes.filter((s): s is string => typeof s === 'string') : [],
      tokenKind: raw.tokenKind ?? 'unknown',
      verifiedAt: typeof raw.verifiedAt === 'number' ? raw.verifiedAt : 0,
    };
  }

  private async saveAccountMeta(meta: GitHubAccountMeta | undefined): Promise<void> {
    try {
      await Promise.resolve(this.context.globalState?.update(GITHUB_ACCOUNT_META_KEY, meta));
    } catch {
      // 忽略只读或精简 Mock globalState 异常
    }
  }

  private async trySilentVsCodeSession(requirePrivateRepo = false): Promise<ResolvedGitHubAuth | undefined> {
    if (!hasVsCodeGitHubAuthApi()) return undefined;
    const scopeCandidates = requirePrivateRepo ? [['repo'], ['public_repo']] : [['repo'], ['public_repo']];
    for (const scopes of scopeCandidates) {
      try {
        const session = await vscode.authentication.getSession('github', scopes, { silent: true });
        if (session?.accessToken) {
          return {
            token: session.accessToken,
            source: 'vscode-oauth',
            tokenKind: 'oauth',
            login: session.account?.label || undefined,
            scopes: Array.from(session.scopes ?? scopes),
          };
        }
      } catch {
        // 某些精简 Web/Mock 宿主未注册 github auth provider，安全回退
      }
    }
    return undefined;
  }

  async getToken(options?: {
    allowVsCodeSession?: boolean;
    requirePrivateRepo?: boolean;
  }): Promise<ResolvedGitHubAuth | undefined> {
    const stored = (await this.context.secrets.get(GITHUB_TOKEN_SECRET_KEY))?.trim();
    if (stored) {
      const meta = this.getStoredAccountMeta();
      return {
        token: stored,
        source: 'pat',
        tokenKind: meta?.tokenKind ?? classifyGitHubToken(stored),
        login: meta?.login,
        name: meta?.name,
        scopes: meta?.scopes ?? [],
      };
    }

    if (options?.allowVsCodeSession !== false) {
      return this.trySilentVsCodeSession(Boolean(options?.requirePrivateRepo));
    }
    return undefined;
  }

  async getStatus(options?: { refreshRemote?: boolean }): Promise<GitHubAuthStatus> {
    const resolved = await this.getToken({ allowVsCodeSession: true });
    if (!resolved) {
      return { loggedIn: false, scopes: [] };
    }

    if (resolved.source === 'pat' && (options?.refreshRemote || !resolved.login)) {
      const checked = await verifyGitHubToken(resolved.token, this.fetchFn);
      if (checked.ok && checked.login) {
        const meta: GitHubAccountMeta = {
          login: checked.login,
          name: checked.name,
          scopes: checked.scopes,
          tokenKind: checked.tokenKind,
          verifiedAt: Date.now(),
        };
        await this.saveAccountMeta(meta);
        this.onDidChange?.();
        return {
          loggedIn: true,
          source: 'pat',
          tokenKind: checked.tokenKind,
          login: checked.login,
          name: checked.name,
          scopes: checked.scopes,
        };
      }
    }

    return {
      loggedIn: true,
      source: resolved.source,
      tokenKind: resolved.tokenKind,
      login: resolved.login,
      name: resolved.name,
      scopes: resolved.scopes,
    };
  }

  async interactiveLogin(options?: {
    reason?: string;
    requirePrivateRepo?: boolean;
  }): Promise<ResolvedGitHubAuth | undefined> {
    type LoginMethodId = 'vscode-oauth' | 'pat-public-pr' | 'pat-full-repo' | 'pat-fine-grained' | 'pat-paste';
    const items: Array<vscode.QuickPickItem & { id: LoginMethodId; preset?: GitHubPatPreset }> = [];

    const preferDesktopOAuth = isDesktopVsCodeHost() && hasVsCodeGitHubAuthApi();
    if (preferDesktopOAuth) {
      items.push({
        id: 'vscode-oauth',
        label: '$(github) 使用 VS Code 原生 GitHub 账号一键登录（推荐 · OAuth）',
        description: '桌面版 VS Code 免手工复制 Token',
        detail: '直接调用 VS Code 内置 GitHub 认证完成授权，与本地 GitHub 账号保持同步。',
      });
    }

    if (options?.requirePrivateRepo) {
      items.push({
        id: 'pat-full-repo',
        preset: 'full-repo',
        label: '$(lock) 前往 GitHub 生成完整仓库 PAT（推荐 · 自动勾选 repo）',
        description: '支持导入私有仓 + Fork & 跨仓提 PR',
        detail: '打开预填好的 GitHub Token 页面，只需滑到底部点「Generate token」并复制粘贴回来。',
      });
      items.push({
        id: 'pat-public-pr',
        preset: 'public-pr',
        label: '$(key) 前往 GitHub 生成公开仓 PAT（自动勾选 public_repo）',
        description: '最小权限 · 仅用于公开仓 Fork & 提 PR',
        detail: '打开预填好的 GitHub Token 页面（无法拉取私有仓库）。',
      });
    } else {
      items.push({
        id: 'pat-public-pr',
        preset: 'public-pr',
        label: '$(key) 前往 GitHub 生成公开仓 PAT（推荐 · 自动勾选 public_repo）',
        description: '最小权限 · 支持 Fork 与向 Mambo 提 PR',
        detail: '打开预填好的 GitHub Token 页面，只需滑到底部点绿色「Generate token」并复制粘贴回来。',
      });
      items.push({
        id: 'pat-full-repo',
        preset: 'full-repo',
        label: '$(lock) 前往 GitHub 生成完整仓库 PAT（自动勾选 repo）',
        description: '支持导入实验室私有仓 + 提 PR',
        detail: '需要拉取或提交战队私有 GitHub 仓库时选择此项。',
      });
    }

    items.push({
      id: 'pat-fine-grained',
      preset: 'fine-grained',
      label: '$(shield) 前往 GitHub 生成 Fine-grained PAT（仅本人仓库）',
      description: '自动预填 Contents & Pull Requests 写权限',
      detail: '注意：GitHub 限制 Fine-grained PAT 跨仓 Fork 外部公开仓，向他人仓库提 PR 建议使用 Classic PAT。',
    });

    items.push({
      id: 'pat-paste',
      label: '$(clippy) 我已有 GitHub PAT，直接粘贴',
      description: '支持 ghp_... 或 github_pat_...',
      detail: '仅加密保存于本地浏览器 / VS Code SecretStorage，绝不上传任何第三方后端。',
    });

    const title = options?.reason
      ? `GitHub 登录（${options.reason}）`
      : 'GitHub 登录（仅加密存本地 SecretStorage，零第三方后端）';

    let picked: (vscode.QuickPickItem & { id: LoginMethodId; preset?: GitHubPatPreset }) | undefined;
    if (typeof vscode.window.showQuickPick === 'function') {
      picked = await vscode.window.showQuickPick(items, {
        title,
        placeHolder: '选择登录方式：打开预填权限的 GitHub 创建页，或直接粘贴已有 PAT',
        ignoreFocusOut: true,
      });
      if (!picked) return undefined;
    } else {
      // 极简 Mock 环境没有 showQuickPick 时直接回退到密码输入框，保持旧单测完全兼容
      picked = items[items.length - 1];
    }

    if (picked.id === 'vscode-oauth') {
      try {
        const scopes = options?.requirePrivateRepo ? ['repo'] : ['repo'];
        const session = await vscode.authentication.getSession('github', scopes, { createIfNone: true });
        if (!session?.accessToken) return undefined;
        this.onDidChange?.();
        const login = session.account?.label || 'GitHub User';
        void vscode.window.showInformationMessage(`已通过 VS Code 原生 GitHub 账号登录：@${login}`);
        return {
          token: session.accessToken,
          source: 'vscode-oauth',
          tokenKind: 'oauth',
          login,
          scopes: Array.from(session.scopes ?? scopes),
        };
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        void vscode.window.showWarningMessage(`VS Code 原生 GitHub 登录未完成（${msg}），可改用 PAT 方式登录。`);
        return undefined;
      }
    }

    if (picked.preset && typeof vscode.env?.openExternal === 'function') {
      const createUrl = buildGitHubPatCreateUrl(picked.preset);
      try {
        await vscode.env.openExternal(vscode.Uri.parse(createUrl));
      } catch {
        // 浏览器拦截弹窗时仍继续弹出输入框，并在提示里展示 URL
      }
    }

    const promptHint = picked.preset
      ? '已打开 GitHub Token 创建页：滑到底部点击绿色「Generate token」，复制后粘贴到此处并回车（仅加密保存在本地 SecretStorage）'
      : '输入 GitHub Personal Access Token（仅加密保存于本地 SecretStorage，不上传任何第三方后端）';

    const rawInput = await vscode.window.showInputBox({
      title: '粘贴 GitHub Personal Access Token',
      prompt: promptHint,
      placeHolder: 'ghp_xxxxxxxxxxxxxxxxxxxx 或 github_pat_...',
      password: true,
      ignoreFocusOut: true,
      validateInput: validatePatInput,
    });
    if (!rawInput?.trim()) return undefined;

    const token = rawInput.trim();
    const checked = await verifyGitHubToken(token, this.fetchFn);

    if (!checked.ok) {
      if (checked.networkError) {
        const saveAnyway = '仍先保存（离线/稍后校验）';
        const decision = await vscode.window.showWarningMessage(
          `${checked.message}。如果你当前处于离线环境，仍可先加密保存此 Token。`,
          saveAnyway,
          '取消'
        );
        if (decision !== saveAnyway) return undefined;
        await this.context.secrets.store(GITHUB_TOKEN_SECRET_KEY, token);
        await this.saveAccountMeta(undefined);
        this.onDidChange?.();
        return {
          token,
          source: 'pat',
          tokenKind: checked.tokenKind,
          scopes: [],
        };
      }

      const retryLabel = '重新输入 Token';
      const choice = await vscode.window.showErrorMessage(
        `GitHub Token 校验失败：${checked.message}`,
        retryLabel
      );
      if (choice === retryLabel) {
        return this.interactiveLogin(options);
      }
      return undefined;
    }

    await this.context.secrets.store(GITHUB_TOKEN_SECRET_KEY, token);
    const meta: GitHubAccountMeta = {
      login: checked.login!,
      name: checked.name,
      scopes: checked.scopes,
      tokenKind: checked.tokenKind,
      verifiedAt: Date.now(),
    };
    await this.saveAccountMeta(meta);
    this.onDidChange?.();

    const scopeSummary = checked.scopes.length > 0 ? checked.scopes.join(', ') : formatTokenKindLabel(checked.tokenKind);
    if (
      options?.requirePrivateRepo &&
      checked.tokenKind === 'classic-pat' &&
      !checked.scopes.includes('repo')
    ) {
      void vscode.window.showWarningMessage(
        `已登录 @${checked.login}（权限: ${scopeSummary}），但导入私有仓需要勾选 repo 权限；若稍后访问私有仓失败，请重新生成勾选 repo 的 Token。`
      );
    } else {
      void vscode.window.showInformationMessage(
        `GitHub 登录成功：@${checked.login}（${scopeSummary}，已加密存入本地 SecretStorage）`
      );
    }

    return {
      token,
      source: 'pat',
      tokenKind: checked.tokenKind,
      login: checked.login,
      name: checked.name,
      scopes: checked.scopes,
    };
  }

  async logout(): Promise<{ clearedPat: boolean; hasVsCodeSession: boolean }> {
    const existing = await this.context.secrets.get(GITHUB_TOKEN_SECRET_KEY);
    if (existing) {
      await this.context.secrets.delete(GITHUB_TOKEN_SECRET_KEY);
    }
    await this.saveAccountMeta(undefined);
    this.onDidChange?.();
    const vsSession = await this.trySilentVsCodeSession(false);
    return {
      clearedPat: Boolean(existing),
      hasVsCodeSession: Boolean(vsSession),
    };
  }

  async manageAccount(): Promise<void> {
    const status = await this.getStatus({ refreshRemote: false });
    if (!status.loggedIn) {
      await this.interactiveLogin();
      return;
    }

    const identity = status.login ? `@${status.login}` : '已配置 PAT';
    const scopeInfo =
      status.scopes.length > 0
        ? `Scopes: ${status.scopes.join(', ')}`
        : formatTokenKindLabel(status.tokenKind);
    const sourceLabel = status.source === 'vscode-oauth' ? 'VS Code 原生 GitHub 账号' : '本地加密 PAT';

    type ManageAction = 'refresh' | 'switch' | 'open-tokens' | 'logout';
    const items: Array<vscode.QuickPickItem & { action: ManageAction }> = [
      {
        action: 'refresh',
        label: `$(refresh) 重新校验当前账号 (${identity})`,
        description: `${sourceLabel} · ${scopeInfo}`,
        detail: '联网调用 api.github.com/user 检查令牌有效性与当前授权范围',
      },
      {
        action: 'switch',
        label: '$(key) 更换 Token / 重新登录 GitHub',
        description: '打开预填权限页生成新 PAT 或切换账号',
      },
      {
        action: 'open-tokens',
        label: '$(globe) 在 GitHub 查看与管理我的 Tokens',
        description: 'https://github.com/settings/tokens',
      },
      {
        action: 'logout',
        label: '$(sign-out) 退出登录（清除本地 SecretStorage 中的 PAT）',
        description: status.source === 'vscode-oauth' ? '原生 VS Code 会话需在左下角 Accounts 登出' : '立即从本机浏览器/VS Code 移除',
      },
    ];

    const picked = await vscode.window.showQuickPick(items, {
      title: `GitHub 账号管理 — ${identity}`,
      placeHolder: `${sourceLabel} · ${scopeInfo}`,
      ignoreFocusOut: true,
    });
    if (!picked) return;

    if (picked.action === 'refresh') {
      const refreshed = await this.getStatus({ refreshRemote: true });
      if (refreshed.loggedIn) {
        const scopesText =
          refreshed.scopes.length > 0 ? refreshed.scopes.join(', ') : formatTokenKindLabel(refreshed.tokenKind);
        void vscode.window.showInformationMessage(
          `GitHub 令牌有效：@${refreshed.login ?? 'unknown'}（${scopesText}）`
        );
      } else {
        void vscode.window.showWarningMessage('当前未检测到有效的 GitHub 登录凭证。');
      }
      return;
    }
    if (picked.action === 'switch') {
      await this.interactiveLogin();
      return;
    }
    if (picked.action === 'open-tokens') {
      await vscode.env?.openExternal?.(vscode.Uri.parse('https://github.com/settings/tokens'));
      return;
    }
    if (picked.action === 'logout') {
      const res = await this.logout();
      if (res.clearedPat) {
        void vscode.window.showInformationMessage('已清除本地 SecretStorage 中保存的 GitHub PAT。');
      } else if (res.hasVsCodeSession) {
        void vscode.window.showInformationMessage(
          '当前使用的是 VS Code 原生 GitHub 账号，请在左下角「Accounts」图标处退出登录。'
        );
      } else {
        void vscode.window.showInformationMessage('当前无本地保存的 GitHub PAT。');
      }
    }
  }
}
