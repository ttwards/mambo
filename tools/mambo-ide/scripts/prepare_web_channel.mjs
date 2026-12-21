// SPDX-License-Identifier: Apache-2.0
// Run on the assembled site so a previously tagged source tree can be previewed
// without cherry-picking the release workflow into it.
import fs from 'node:fs';
import path from 'node:path';
import { gunzipSync } from 'node:zlib';
import { pathToFileURL } from 'node:url';

export function prepareChannel(root, channel, commit) {
  if (!['alpha', 'beta', 'production'].includes(channel) || !/^[0-9a-f]{40}$/.test(commit)) {
    throw new Error('Invalid Web IDE channel or source commit');
  }
  const read = name => fs.readFileSync(path.join(root, name), 'utf8');
  const write = (name, text) => fs.writeFileSync(path.join(root, name), text);
  const manifest = JSON.parse(read('assets-manifest.json'));
  const seed = JSON.parse(gunzipSync(fs.readFileSync(path.join(root, 'assets/workspace-seed.json.gz'))));
  if (manifest.commit !== commit || seed.commit !== commit || fs.existsSync(path.join(root, 'preview'))) {
    throw new Error('Expected a single site built at the requested commit');
  }
  const preview = channel !== 'production';
  const label = channel.toUpperCase() + ' · ' + commit.slice(0, 8);
  const patch = (file, replacements) => {
    let text = read(file);
    for (const [from, to] of replacements) {
      if (!text.includes(from)) throw new Error('Unsupported site layout in ' + file + ' for ' + from);
      text = text.replaceAll(from, to);
    }
    write(file, text);
  };
  if (preview) {
    // Production and preview share a Pages origin. Separate application data
    // and bridge traffic. Browser device grants still belong to the origin.
    const names = keys => keys.map(key => [key, key.replace('mambo-', 'mambo-preview-')]);
    patch('extensions/mambo-vscode/dist/web/extension.js', names([
      'mambo-fs-v', 'mambo-assets-v', 'mambo-assets-cache-v', 'mambo-zephyr-tree-v',
      'mambo-ide-object-cache', 'mambo-hw-bridge', 'mambo-mcp',
    ]));
    patch('mambo-hw-bridge.js', names(['mambo-hw-bridge', 'mambo-ide-offline-']));
    patch('webmcp-host-shim.js', names(['mambo-mcp']));
    patch('sw-offline.js', names(['mambo-ide-offline-']));
    patch('index.html', [
      ['Mambo Web IDE', 'Mambo Web IDE · ' + label],
      ["scheme: 'mambo-fs', path: '/mambo'", "scheme: 'mambo-fs', authority: 'preview', path: '/mambo'"],
      ['</head>', '<style>body::after{content:"' + label +
        '";position:fixed;top:1px;right:15%;z-index:99999;background:#fbd369;color:#18202b;' +
        'padding:2px 7px;border-radius:3px;font:600 11px/16px monospace;pointer-events:none}</style></head>'],
    ]);
    const pwa = JSON.parse(read('manifest.webmanifest'));
    pwa.name = 'Mambo Web IDE · ' + label;
    pwa.short_name = 'Mambo Preview';
    write('manifest.webmanifest', JSON.stringify(pwa, null, 2) + '\n');
  } else {
    // The root worker also controls initial navigation to the nested preview.
    const fetchHook = 'const url = new URL(req.url);';
    patch('sw-offline.js', [[fetchHook, fetchHook +
      '\n    if (url.href.startsWith(new URL("preview/", self.registration.scope).href)) return;']]);
  }
  write('channel.json', JSON.stringify({ channel, commit }, null, 2) + '\n');
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  prepareChannel(...process.argv.slice(2));
}
