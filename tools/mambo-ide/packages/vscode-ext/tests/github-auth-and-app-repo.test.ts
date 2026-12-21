// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import esbuild from 'esbuild';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ideRoot = path.resolve(__dirname, '../../..');

function loadBundledModule<T>(entryRel: string, mockVscode: Record<string, unknown>): T {
  const res = esbuild.buildSync({
    entryPoints: [path.join(ideRoot, entryRel)],
    bundle: true,
    write: false,
    format: 'cjs',
    platform: 'node',
    target: 'node20',
    external: ['vscode'],
  });
  const code = res.outputFiles[0].text;
  const mod: { exports: Record<string, unknown> } = { exports: {} };
  const nodeRequire = createRequire(import.meta.url);
  const customRequire = (id: string) => {
    if (id === 'vscode') return mockVscode;
    return nodeRequire(id);
  };
  const fn = new Function('require', 'module', 'exports', code);
  fn(customRequire, mod, mod.exports);
  return mod.exports as T;
}

interface MockVscodeControl {
  mockVscode: Record<string, unknown>;
  secretsMap: Map<string, string>;
  globalStateMap: Map<string, unknown>;
  openedUrls: string[];
  infoMessages: string[];
  warnMessages: string[];
  errorMessages: string[];
  setUiKind(kind: number): void;
  setQuickPickResponse(fn: (items: Array<Record<string, unknown>>) => unknown): void;
  setInputBoxResponse(fn: () => string | undefined): void;
  setAuthSession(session: { accessToken: string; account: { label: string }; scopes: string[] } | undefined): void;
  createContext(): import('vscode').ExtensionContext;
}

function createAuthMockVscode(): MockVscodeControl {
  const secretsMap = new Map<string, string>();
  const globalStateMap = new Map<string, unknown>();
  const openedUrls: string[] = [];
  const infoMessages: string[] = [];
  const warnMessages: string[] = [];
  const errorMessages: string[] = [];

  let uiKind = 2; // Web by default
  let quickPickHandler: (items: Array<Record<string, unknown>>) => unknown = (items) => items[0];
  let inputBoxHandler: () => string | undefined = () => undefined;
  let authSession: { accessToken: string; account: { label: string }; scopes: string[] } | undefined;

  const mockVscode: Record<string, unknown> = {
    UIKind: { Desktop: 1, Web: 2 },
    Uri: {
      parse: (raw: string) => ({ toString: () => raw, raw }),
    },
    env: {
      get uiKind() {
        return uiKind;
      },
      openExternal: async (uri: { toString(): string }) => {
        openedUrls.push(uri.toString());
        return true;
      },
    },
    authentication: {
      getSession: async (_providerId: string, _scopes: string[], _opts?: { createIfNone?: boolean; silent?: boolean }) =>
        authSession,
    },
    window: {
      showQuickPick: async (items: Array<Record<string, unknown>>) => quickPickHandler(items),
      showInputBox: async () => inputBoxHandler(),
      showInformationMessage: async (msg: string) => {
        infoMessages.push(msg);
        return undefined;
      },
      showWarningMessage: async (msg: string, ...items: string[]) => {
        warnMessages.push(msg);
        return items[0];
      },
      showErrorMessage: async (msg: string) => {
        errorMessages.push(msg);
        return undefined;
      },
    },
  };

  return {
    mockVscode,
    secretsMap,
    globalStateMap,
    openedUrls,
    infoMessages,
    warnMessages,
    errorMessages,
    setUiKind: (k) => {
      uiKind = k;
    },
    setQuickPickResponse: (fn) => {
      quickPickHandler = fn;
    },
    setInputBoxResponse: (fn) => {
      inputBoxHandler = fn;
    },
    setAuthSession: (s) => {
      authSession = s;
    },
    createContext: () =>
      ({
        secrets: {
          get: async (k: string) => secretsMap.get(k),
          store: async (k: string, v: string) => {
            secretsMap.set(k, v);
          },
          delete: async (k: string) => {
            secretsMap.delete(k);
          },
        },
        globalState: {
          get: <T>(k: string) => globalStateMap.get(k) as T,
          update: async (k: string, v: unknown) => {
            if (v === undefined) globalStateMap.delete(k);
            else globalStateMap.set(k, v);
          },
        },
      }) as unknown as import('vscode').ExtensionContext,
  };
}

test('1. buildGitHubPatCreateUrl 生成三种官方预填权限 URL，validatePatInput 拒绝非法输入', () => {
  const ctrl = createAuthMockVscode();
  const authMod = loadBundledModule<typeof import('../src/github-auth.ts')>(
    'packages/vscode-ext/src/github-auth.ts',
    ctrl.mockVscode
  );

  const pubUrl = new URL(authMod.buildGitHubPatCreateUrl('public-pr'));
  assert.equal(pubUrl.origin + pubUrl.pathname, 'https://github.com/settings/tokens/new');
  assert.equal(pubUrl.searchParams.get('scopes'), 'public_repo');
  assert.equal(pubUrl.searchParams.get('description'), 'Mambo Web IDE');

  const fullUrl = new URL(authMod.buildGitHubPatCreateUrl('full-repo'));
  assert.equal(fullUrl.searchParams.get('scopes'), 'repo');

  const fgUrl = new URL(authMod.buildGitHubPatCreateUrl('fine-grained', { expiresInDays: 60 }));
  assert.equal(fgUrl.origin + fgUrl.pathname, 'https://github.com/settings/personal-access-tokens/new');
  assert.equal(fgUrl.searchParams.get('contents'), 'write');
  assert.equal(fgUrl.searchParams.get('pull_requests'), 'write');
  assert.equal(fgUrl.searchParams.get('expires_in'), '60');

  assert.equal(authMod.classifyGitHubToken('ghp_abc12345678901234567890'), 'classic-pat');
  assert.equal(authMod.classifyGitHubToken('github_pat_11AA_test'), 'fine-grained-pat');
  assert.equal(authMod.classifyGitHubToken('gho_123456'), 'oauth');

  assert.ok(authMod.validatePatInput('https://github.com/settings/tokens'), '应拦截误粘贴 URL');
  assert.ok(authMod.validatePatInput('short'), '应拦截过短字符串');
  assert.equal(authMod.validatePatInput('ghp_1234567890abcdefghij1234567890'), undefined);
});

test('2. GitHubAuthManager Web 端一键跳预填页 + 校验保存 + 状态查询 + 退出登录闭环', async () => {
  const ctrl = createAuthMockVscode();
  const authMod = loadBundledModule<typeof import('../src/github-auth.ts')>(
    'packages/vscode-ext/src/github-auth.ts',
    ctrl.mockVscode
  );

  let changedCount = 0;
  const mockFetch: import('../src/github-auth.ts').FetchLike = async (url, init) => {
    assert.equal(url, 'https://api.github.com/user');
    assert.equal(init?.headers?.Authorization, 'Bearer ghp_validtoken1234567890abcd');
    return {
      ok: true,
      status: 200,
      headers: { get: (k) => (k.toLowerCase() === 'x-oauth-scopes' ? 'public_repo, read:user' : null) },
      json: async () => ({ login: 'CaptainKAZ', name: 'Kaz' }),
    };
  };

  const mgr = new authMod.GitHubAuthManager(ctrl.createContext(), () => {
    changedCount++;
  }, mockFetch);

  // Web 端选择第一项（推荐公开仓 PAT）
  ctrl.setQuickPickResponse((items) => {
    assert.ok(String(items[0].label).includes('public_repo'), 'Web 端首选项应为公开仓 Classic PAT');
    return items[0];
  });
  ctrl.setInputBoxResponse(() => 'ghp_validtoken1234567890abcd');

  const res = await mgr.interactiveLogin();
  assert.ok(res, '登录应成功返回');
  assert.equal(res.login, 'CaptainKAZ');
  assert.equal(res.source, 'pat');
  assert.deepEqual(res.scopes, ['public_repo', 'read:user']);
  assert.equal(ctrl.openedUrls.length, 1, '应自动调用 openExternal 打开 GitHub 预填创建页');
  assert.ok(ctrl.openedUrls[0].includes('scopes=public_repo'));
  assert.equal(ctrl.secretsMap.get(authMod.GITHUB_TOKEN_SECRET_KEY), 'ghp_validtoken1234567890abcd');
  assert.ok(changedCount >= 1);

  const st = await mgr.getStatus({ refreshRemote: false });
  assert.equal(st.loggedIn, true);
  assert.equal(st.login, 'CaptainKAZ');
  assert.deepEqual(st.scopes, ['public_repo', 'read:user']);

  const logoutRes = await mgr.logout();
  assert.equal(logoutRes.clearedPat, true);
  assert.equal(ctrl.secretsMap.has(authMod.GITHUB_TOKEN_SECRET_KEY), false);
  const stAfter = await mgr.getStatus({ refreshRemote: false });
  assert.equal(stAfter.loggedIn, false);
});

test('3. GitHubAuthManager 桌面版 VS Code 优先原生 OAuth，且 401 无效 Token 绝不写入 SecretStorage', async () => {
  const ctrl = createAuthMockVscode();
  const authMod = loadBundledModule<typeof import('../src/github-auth.ts')>(
    'packages/vscode-ext/src/github-auth.ts',
    ctrl.mockVscode
  );

  // 3a. 桌面端首选原生 OAuth
  ctrl.setUiKind(1); // Desktop
  ctrl.setAuthSession({
    accessToken: 'gho_native_vscode_oauth_token_123456',
    account: { label: 'desktop-dev' },
    scopes: ['repo'],
  });
  ctrl.setQuickPickResponse((items) => {
    assert.ok(String(items[0].label).includes('原生 GitHub 账号'), '桌面端首选项应为 VS Code 原生 OAuth');
    return items[0];
  });
  const desktopMgr = new authMod.GitHubAuthManager(ctrl.createContext());
  const oauthRes = await desktopMgr.interactiveLogin();
  assert.ok(oauthRes);
  assert.equal(oauthRes.source, 'vscode-oauth');
  assert.equal(oauthRes.login, 'desktop-dev');
  assert.equal(oauthRes.token, 'gho_native_vscode_oauth_token_123456');

  // 3b. 无效 Token (401) 拒绝保存
  ctrl.setUiKind(2); // Web
  ctrl.setAuthSession(undefined);
  ctrl.setQuickPickResponse((items) => items[items.length - 1]); // 直接粘贴
  ctrl.setInputBoxResponse(() => 'ghp_expired_invalid_token_123456');
  const badFetch: import('../src/github-auth.ts').FetchLike = async () => ({
    ok: false,
    status: 401,
    headers: { get: () => null },
    json: async () => ({ message: 'Bad credentials' }),
  });
  const webMgr = new authMod.GitHubAuthManager(ctrl.createContext(), undefined, badFetch);
  const failedRes = await webMgr.interactiveLogin();
  assert.equal(failedRes, undefined, '401 无效 Token 不应返回成功');
  assert.equal(ctrl.secretsMap.has(authMod.GITHUB_TOKEN_SECRET_KEY), false, '无效 Token 不得存入 SecretStorage');
  assert.ok(ctrl.errorMessages.some((m) => m.includes('401')));
});

test('4. buildNewAppScaffoldFiles 生成标准 SPDX 六件套 + createGitHubAppRepo 原子建仓推送与错误处理', async () => {
  const ctrl = createAuthMockVscode();
  const repoMod = loadBundledModule<typeof import('../src/repo-workspace-manager.ts')>(
    'packages/vscode-ext/src/repo-workspace-manager.ts',
    ctrl.mockVscode
  );

  assert.equal(repoMod.validateNewAppName('my_infantry-01'), undefined);
  assert.ok(repoMod.validateNewAppName('../evil'), '应拦截路径穿越');
  assert.ok(repoMod.validateNewAppName('bad name'), '应拦截空格');

  const files = repoMod.buildNewAppScaffoldFiles({
    appName: 'my-gimbal',
    board: 'dm_mc02',
    repoFullName: 'CaptainKAZ/my-gimbal',
  });
  assert.deepEqual(
    Object.keys(files).sort(),
    ['CMakeLists.txt', 'README.md', 'app.overlay', 'prj.conf', 'src/main.c', 'west.yml']
  );
  assert.ok(files['CMakeLists.txt'].includes('project(my_gimbal)'), 'CMake project 名应自动规范化');
  assert.ok(files['src/main.c'].startsWith('/* SPDX-License-Identifier: Apache-2.0 */'));
  assert.ok(files['west.yml'].includes('url-base: https://github.com/ttwards'));
  assert.ok(files['README.md'].includes('?repo=CaptainKAZ/my-gimbal&board=dm_mc02'));
  for (const [p, content] of Object.entries(files)) {
    assert.ok(!content.includes('\r'), `${p} 必须使用纯 LF 换行`);
  }

  // 4a. 完整建仓 -> 读 ref（模拟首次 404 后重试成功）-> 读 commit -> 建 tree -> 建 commit -> 更新 ref
  const calls: Array<{ method: string; url: string }> = [];
  let refAttempts = 0;
  const okFetch = (async (input: string | URL, init?: RequestInit) => {
    const url = String(input);
    const method = init?.method ?? 'GET';
    calls.push({ method, url });
    if (method === 'POST' && url === 'https://api.github.com/user/repos') {
      const body = JSON.parse(String(init?.body)) as { name: string; private: boolean; auto_init: boolean };
      assert.equal(body.name, 'my-gimbal');
      assert.equal(body.private, false);
      assert.equal(body.auto_init, true);
      return new Response(
        JSON.stringify({
          full_name: 'CaptainKAZ/my-gimbal',
          html_url: 'https://github.com/CaptainKAZ/my-gimbal',
          default_branch: 'main',
          private: false,
        }),
        { status: 201 }
      );
    }
    if (method === 'GET' && url.endsWith('/git/ref/heads/main')) {
      refAttempts++;
      if (refAttempts === 1) return new Response('not ready', { status: 404 });
      return new Response(JSON.stringify({ object: { sha: 'base-commit-sha' } }), { status: 200 });
    }
    if (method === 'GET' && url.endsWith('/git/commits/base-commit-sha')) {
      return new Response(JSON.stringify({ tree: { sha: 'base-tree-sha' } }), { status: 200 });
    }
    if (method === 'POST' && url.endsWith('/git/trees')) {
      const body = JSON.parse(String(init?.body)) as { tree: Array<{ path: string }> };
      assert.equal(body.tree.length, 6, '应一次性原子提交 6 个模板文件');
      return new Response(JSON.stringify({ sha: 'new-tree-sha' }), { status: 201 });
    }
    if (method === 'POST' && url.endsWith('/git/commits')) {
      return new Response(JSON.stringify({ sha: 'new-commit-sha' }), { status: 201 });
    }
    if (method === 'PATCH' && url.endsWith('/git/refs/heads/main')) {
      return new Response(JSON.stringify({ ref: 'refs/heads/main' }), { status: 200 });
    }
    return new Response('unexpected', { status: 500 });
  }) as typeof fetch;

  const created = await repoMod.createGitHubAppRepo({
    repoName: 'my-gimbal',
    isPrivate: false,
    token: 'ghp_test1234567890abcdefghij',
    files,
    fetchFn: okFetch,
    retryDelayMs: 0,
  });
  assert.equal(created.ok, true);
  assert.equal(created.repo, 'CaptainKAZ/my-gimbal');
  assert.equal(created.defaultBranch, 'main');
  assert.equal(refAttempts, 2, '应支持新仓首次 ref 404 后自动重试');
  assert.equal(calls.length, 7);

  // 4b. 403 权限不足 & 422 同名仓冲突提示
  const err403 = await repoMod.createGitHubAppRepo({
    repoName: 'private-bot',
    isPrivate: true,
    token: 'github_pat_limited',
    files,
    fetchFn: (async () => new Response('forbidden', { status: 403 })) as typeof fetch,
  });
  assert.equal(err403.ok, false);
  assert.equal(err403.statusCode, 403);
  assert.ok(err403.message.includes('Classic PAT') && err403.message.includes('repo'));

  const err422 = await repoMod.createGitHubAppRepo({
    repoName: 'existing-bot',
    isPrivate: false,
    token: 'ghp_test1234567890abcdefghij',
    files,
    fetchFn: (async () => new Response('exists', { status: 422 })) as typeof fetch,
  });
  assert.equal(err422.ok, false);
  assert.equal(err422.statusCode, 422);
  assert.ok(err422.message.includes('已存在'));
});

test('5. 侧边栏一级外显区：新建 App、导入 GitHub、本地目录、GitHub 登录与 Commit & PR 绝不折叠进二级菜单', () => {
  const ctrl = createAuthMockVscode();
  const sidebarMod = loadBundledModule<typeof import('../src/sidebar-view.ts')>(
    'packages/vscode-ext/src/sidebar-view.ts',
    ctrl.mockVscode
  );

  let renderedHtml = '';
  const provider = new sidebarMod.MamboSidebarViewProvider({
    getState: () => ({
      app: 'template',
      board: 'robomaster_board_c',
      runner: 'stlink',
      swdSpeedKhz: 0,
      flashVerify: true,
      flashReset: true,
      optLevel: 'default',
      optAll: false,
      pristine: false,
      debug: false,
      verbose: false,
      tracing: false,
      extraOverlay: '',
      extraConf: '',
      authMode: 'prompt',
      apps: ['template'],
      workspaceMode: 'memory',
      dirtyCount: 0,
    }),
    onStateChange: () => {},
    onAction: async () => {},
  });

  provider.resolveWebviewView({
    webview: {
      cspSource: 'https://ttwards.github.io',
      options: {},
      set html(v: string) {
        renderedHtml = v;
      },
      get html() {
        return renderedHtml;
      },
      onDidReceiveMessage: () => ({ dispose() {} }),
      postMessage: async () => true,
    },
  } as unknown as import('vscode').WebviewView);

  const firstDetailsIdx = renderedHtml.indexOf('<details');
  assert.ok(firstDetailsIdx > 0, '侧边栏应包含折叠二级菜单');
  const topLevelHtml = renderedHtml.slice(0, firstDetailsIdx);
  const foldedHtml = renderedHtml.slice(firstDetailsIdx);

  for (const action of ['createAppRepo', 'importRepo', 'openLocalFolder', 'githubAuth', 'createPr']) {
    assert.ok(
      topLevelHtml.includes(`data-action="${action}"`),
      `核心入口 "${action}" 必须位于侧边栏顶部一级外显区（<details> 之前）`
    );
    assert.ok(
      !foldedHtml.includes(`data-action="${action}"`),
      `核心入口 "${action}" 不应重复夹在 <details> 二级折叠菜单内`
    );
  }
});
