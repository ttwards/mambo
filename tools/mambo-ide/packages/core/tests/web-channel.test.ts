// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { mkdtempSync, readFileSync, rmSync, writeFileSync, mkdirSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { gzipSync } from 'node:zlib';
import { prepareChannel } from '../../../scripts/prepare_web_channel.mjs';

for (const channel of ['alpha', 'beta', 'production']) {
  test('Pages channel isolation and source pinning: ' + channel, t => {
    const root = mkdtempSync(join(tmpdir(), 'mambo-channel-'));
    t.after(() => rmSync(root, { recursive: true, force: true }));
    const commit = 'a'.repeat(40);
    const read = (path: string) => readFileSync(join(root, path), 'utf8');
    const write = (path: string, content: string | Buffer) => writeFileSync(join(root, path), content);
    const ext = 'extensions/mambo-vscode/dist/web/extension.js';
    mkdirSync(join(root, 'assets'));
    mkdirSync(join(root, 'extensions/mambo-vscode/dist/web'), { recursive: true });
    write('assets-manifest.json', JSON.stringify({ commit }));
    write('assets/workspace-seed.json.gz', gzipSync(JSON.stringify({ commit })));
    write('manifest.webmanifest', '{}');
    write('sw-offline.js', 'mambo-ide-offline- const url = new URL(req.url);');
    write('mambo-hw-bridge.js', 'mambo-hw-bridge mambo-ide-offline-');
    write('webmcp-host-shim.js', 'mambo-mcp');
    write('index.html', "Mambo Web IDE</head> scheme: 'mambo-fs', path: '/mambo'");
    write(ext, 'mambo-fs-v4 mambo-assets-v1 mambo-assets-cache-v1 mambo-zephyr-tree-v1 mambo-ide-object-cache mambo-hw-bridge mambo-mcp');
    assert.throws(() => prepareChannel(root, channel, 'b'.repeat(40)));
    assert.throws(() => prepareChannel(root, 'unknown', commit));
    prepareChannel(root, channel, commit);
    assert.deepEqual(JSON.parse(read('channel.json')), { channel, commit });
    if (channel === 'production') {
      assert.match(read(ext), /mambo-fs-v4/);
      assert.ok(read('sw-offline.js').includes('preview/'));
    } else {
      assert.ok(read('index.html').includes(channel.toUpperCase()));
      assert.match(read(ext), /mambo-preview-fs-v4/);
      assert.match(read('mambo-hw-bridge.js'), /mambo-preview-hw-bridge/);
      assert.match(read('webmcp-host-shim.js'), /mambo-preview-mcp/);
      assert.match(read('sw-offline.js'), /mambo-preview-ide-offline-/);
    }
    mkdirSync(join(root, 'preview'));
    assert.throws(() => prepareChannel(root, channel, commit));
  });
}
