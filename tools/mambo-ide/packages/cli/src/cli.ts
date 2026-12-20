#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0

import {
  DEFAULT_BRIDGE_HOST,
  DEFAULT_BRIDGE_PORT,
  MamboStdioMcpServer,
  MamboWsBridge,
  isLoopbackHost,
} from './mcp-server.js';

function printHelp(): void {
  process.stderr.write(
    [
      'Usage: npx @mambo/cli mcp [--port 17890] [--host 127.0.0.1]',
      '',
      'Options:',
      '  mcp             Start local stdio MCP server & loopback WebSocket bridge',
      '  --port <num>    WebSocket bridge port (default: 17890)',
      '  --host <addr>   Loopback bind address only (127.0.0.1 | localhost | ::1)',
      '  --version, -v   Show version',
      '  --help, -h      Show help',
      '',
    ].join('\n')
  );
}

async function main(): Promise<void> {
  const args = process.argv.slice(2);
  if (args.includes('--help') || args.includes('-h') || args.length === 0) {
    printHelp();
    return;
  }
  if (args.includes('--version') || args.includes('-v')) {
    process.stdout.write('1.0.0\n');
    return;
  }

  const command = args[0];
  if (command !== 'mcp') {
    process.stderr.write(`Unknown command: ${command}\n`);
    printHelp();
    process.exitCode = 1;
    return;
  }

  let host = DEFAULT_BRIDGE_HOST;
  let port = DEFAULT_BRIDGE_PORT;
  for (let i = 1; i < args.length; i++) {
    if (args[i] === '--host' && args[i + 1]) {
      host = args[++i];
    } else if (args[i] === '--port' && args[i + 1]) {
      const parsed = Number(args[++i]);
      if (!Number.isInteger(parsed) || parsed < 1 || parsed > 65535) {
        throw new Error(`Invalid port: ${args[i]}`);
      }
      port = parsed;
    }
  }

  if (!isLoopbackHost(host)) {
    throw new Error(`Security restriction: refusing to bind outside loopback (got ${host})`);
  }

  const bridge = new MamboWsBridge(host, port);
  const server = new MamboStdioMcpServer(bridge);
  await server.runStdio();
}

main().catch((err) => {
  process.stderr.write(`[mambo-cli] fatal: ${err instanceof Error ? err.message : String(err)}\n`);
  process.exitCode = 1;
});
