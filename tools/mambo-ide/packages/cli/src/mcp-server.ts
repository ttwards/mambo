// SPDX-License-Identifier: Apache-2.0

import { createHash } from 'node:crypto';
import { readFile } from 'node:fs/promises';
import { createServer, type IncomingMessage, type Server } from 'node:http';
import { resolve, dirname } from 'node:path';
import type { Duplex } from 'node:stream';
import { fileURLToPath } from 'node:url';
import {
  MAMBO_CLI_TOOLS,
  MAMBO_SKILL_FALLBACK_TEXT,
  MAMBO_SKILL_RESOURCE_URI,
} from './tool-catalog.js';

export const DEFAULT_BRIDGE_HOST = '127.0.0.1';
export const DEFAULT_BRIDGE_PORT = 17890;

const WS_MAGIC_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11';

const LOOPBACK_HOSTS = new Set(['127.0.0.1', 'localhost', '::1']);
const GITHUB_IO_ORIGIN_RE = /^https:\/\/[a-z0-9-]+(?:\.[a-z0-9-]+)*\.github\.io(?::\d+)?$/i;
const LOCALHOST_ORIGIN_RE = /^http:\/\/(?:localhost|127\.0\.0\.1)(?::\d+)?$/i;

/**
 * 严格校验 WebSocket 握手 Origin 白名单：
 * - https://ttwards.github.io
 * - https://*.github.io
 * - http://localhost:*
 * - http://127.0.0.1:*
 */
export function isAllowedOrigin(origin: string | undefined): boolean {
  if (!origin) return false;
  const trimmed = origin.trim();
  if (trimmed === 'https://ttwards.github.io') return true;
  if (GITHUB_IO_ORIGIN_RE.test(trimmed)) return true;
  if (LOCALHOST_ORIGIN_RE.test(trimmed)) return true;
  return false;
}

export function isLoopbackHost(host: string): boolean {
  return LOOPBACK_HOSTS.has(host.trim().toLowerCase());
}

export interface BridgeSessionMeta {
  sessionId: string;
  usbAuthorized: boolean;
  focused: boolean;
  board?: string;
  lastSeenAt: number;
}

interface ActiveWsClient {
  socket: Duplex;
  meta: BridgeSessionMeta;
  rxBuffer: Buffer;
  closed: boolean;
  sendText(text: string): void;
  close(code?: number): void;
}

function encodeWsFrame(opcode: number, payload: Buffer): Buffer {
  const len = payload.length;
  let header: Buffer;
  if (len < 126) {
    header = Buffer.alloc(2);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = len;
  } else if (len < 65536) {
    header = Buffer.alloc(4);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = 126;
    header.writeUInt16BE(len, 2);
  } else {
    header = Buffer.alloc(10);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = 127;
    header.writeBigUInt64BE(BigInt(len), 2);
  }
  return Buffer.concat([header, payload]);
}

function tryDecodeWsFrame(
  buf: Buffer
): { opcode: number; payload: Buffer; bytesConsumed: number } | null {
  if (buf.length < 2) return null;
  const opcode = buf[0] & 0x0f;
  const masked = (buf[1] & 0x80) !== 0;
  let payloadLen = buf[1] & 0x7f;
  let offset = 2;

  if (payloadLen === 126) {
    if (buf.length < 4) return null;
    payloadLen = buf.readUInt16BE(2);
    offset = 4;
  } else if (payloadLen === 127) {
    if (buf.length < 10) return null;
    const big = buf.readBigUInt64BE(2);
    if (big > BigInt(16 * 1024 * 1024)) {
      throw new Error('WebSocket frame too large');
    }
    payloadLen = Number(big);
    offset = 10;
  }

  let maskKey: Buffer | null = null;
  if (masked) {
    if (buf.length < offset + 4) return null;
    maskKey = buf.subarray(offset, offset + 4);
    offset += 4;
  }

  if (buf.length < offset + payloadLen) return null;
  const payload = Buffer.from(buf.subarray(offset, offset + payloadLen));
  if (maskKey) {
    for (let i = 0; i < payload.length; i++) {
      payload[i] ^= maskKey[i & 3];
    }
  }
  return { opcode, payload, bytesConsumed: offset + payloadLen };
}

/**
 * 仅监听本机回环 (127.0.0.1:17890) 的 WebSocket Bridge。
 * 强制 Origin 白名单校验 + 多 Tab sessionId 路由（优先选 usbAuthorized || focused 会话）。
 */
export class MamboWsBridge {
  private server: Server | null = null;
  private readonly clients = new Map<string, ActiveWsClient>();
  private readonly pending = new Map<
    string,
    { resolve: (val: unknown) => void; reject: (err: Error) => void; timer: ReturnType<typeof setTimeout> }
  >();
  private nextReqSeq = 1;
  private actualPort = DEFAULT_BRIDGE_PORT;

  constructor(
    private readonly host = DEFAULT_BRIDGE_HOST,
    private readonly port = DEFAULT_BRIDGE_PORT
  ) {
    if (!isLoopbackHost(host)) {
      throw new Error(`Refusing to bind MamboWsBridge to non-loopback host: ${host}`);
    }
  }

  getPort(): number {
    return this.actualPort;
  }

  listSessions(): BridgeSessionMeta[] {
    return Array.from(this.clients.values()).map((c) => ({ ...c.meta }));
  }

  /**
   * 路由优先级：
   * 1. 显式指定的 sessionId（如仍在线）
   * 2. usbAuthorized === true（且优先 focused，其次最新活跃）
   * 3. focused === true（其次最新活跃）
   * 4. 最新活跃会话
   */
  selectSession(preferredSessionId?: string): ActiveWsClient | undefined {
    if (preferredSessionId) {
      const hit = this.clients.get(preferredSessionId);
      if (hit && !hit.closed) return hit;
    }
    const alive = Array.from(this.clients.values()).filter((c) => !c.closed);
    if (alive.length === 0) return undefined;
    alive.sort((a, b) => {
      const score = (m: BridgeSessionMeta) => (m.usbAuthorized ? 2 : 0) + (m.focused ? 1 : 0);
      const diff = score(b.meta) - score(a.meta);
      if (diff !== 0) return diff;
      return b.meta.lastSeenAt - a.meta.lastSeenAt;
    });
    return alive[0];
  }

  async start(): Promise<number> {
    if (this.server) return this.actualPort;
    const server = createServer((_req, res) => {
      res.writeHead(426, { 'Content-Type': 'text/plain' });
      res.end('Upgrade Required (WebSocket)');
    });

    server.on('upgrade', (req: IncomingMessage, socket: Duplex) => {
      this.handleUpgrade(req, socket);
    });

    await new Promise<void>((resolveStart, rejectStart) => {
      server.once('error', rejectStart);
      server.listen(this.port, this.host, () => {
        server.removeListener('error', rejectStart);
        const addr = server.address();
        if (addr && typeof addr === 'object') {
          this.actualPort = addr.port;
        }
        resolveStart();
      });
    });

    this.server = server;
    return this.actualPort;
  }

  async stop(): Promise<void> {
    for (const client of this.clients.values()) {
      client.close(1001);
    }
    this.clients.clear();
    for (const [, p] of this.pending.entries()) {
      clearTimeout(p.timer);
      p.reject(new Error('Bridge stopped'));
    }
    this.pending.clear();

    if (this.server) {
      const srv = this.server;
      this.server = null;
      await new Promise<void>((resolveClose) => srv.close(() => resolveClose()));
    }
  }

  private handleUpgrade(req: IncomingMessage, socket: Duplex): void {
    const origin = req.headers.origin;
    if (!isAllowedOrigin(origin)) {
      socket.write('HTTP/1.1 403 Forbidden\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOrigin not allowed\r\n');
      socket.destroy();
      return;
    }

    const key = req.headers['sec-websocket-key'];
    if (!key || typeof key !== 'string') {
      socket.write('HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n');
      socket.destroy();
      return;
    }

    const accept = createHash('sha1').update(`${key}${WS_MAGIC_GUID}`).digest('base64');
    socket.write(
      [
        'HTTP/1.1 101 Switching Protocols',
        'Upgrade: websocket',
        'Connection: Upgrade',
        `Sec-WebSocket-Accept: ${accept}`,
        '',
        '',
      ].join('\r\n')
    );

    const tempId = `anon-${Math.random().toString(36).slice(2, 10)}`;
    const client: ActiveWsClient = {
      socket,
      meta: {
        sessionId: tempId,
        usbAuthorized: false,
        focused: false,
        lastSeenAt: Date.now(),
      },
      rxBuffer: Buffer.alloc(0),
      closed: false,
      sendText: (text: string) => {
        if (!client.closed) {
          socket.write(encodeWsFrame(0x1, Buffer.from(text, 'utf8')));
        }
      },
      close: (code = 1000) => {
        if (client.closed) return;
        client.closed = true;
        const closePayload = Buffer.alloc(2);
        closePayload.writeUInt16BE(code, 0);
        try {
          socket.write(encodeWsFrame(0x8, closePayload));
        } catch {
          // ignore
        }
        socket.end();
      },
    };

    this.clients.set(client.meta.sessionId, client);

    socket.on('data', (chunk: Buffer) => {
      client.rxBuffer = Buffer.concat([client.rxBuffer, chunk]);
      try {
        while (true) {
          const frame = tryDecodeWsFrame(client.rxBuffer);
          if (!frame) break;
          client.rxBuffer = client.rxBuffer.subarray(frame.bytesConsumed);
          if (frame.opcode === 0x8) {
            client.close(1000);
            break;
          }
          if (frame.opcode === 0x9) {
            socket.write(encodeWsFrame(0xA, frame.payload));
            continue;
          }
          if (frame.opcode === 0x1) {
            this.handleClientMessage(client, frame.payload.toString('utf8'));
          }
        }
      } catch {
        client.close(1002);
      }
    });

    const cleanup = () => {
      client.closed = true;
      this.clients.delete(client.meta.sessionId);
    };
    socket.on('close', cleanup);
    socket.on('error', cleanup);
  }

  private handleClientMessage(client: ActiveWsClient, raw: string): void {
    let msg: Record<string, unknown>;
    try {
      msg = JSON.parse(raw) as Record<string, unknown>;
    } catch {
      return;
    }

    client.meta.lastSeenAt = Date.now();

    if (msg.type === 'register' || msg.type === 'session_update') {
      const prevId = client.meta.sessionId;
      const nextId = typeof msg.sessionId === 'string' && msg.sessionId.trim() ? msg.sessionId.trim() : prevId;
      if (nextId !== prevId) {
        this.clients.delete(prevId);
        client.meta.sessionId = nextId;
        this.clients.set(nextId, client);
      }
      if (typeof msg.usbAuthorized === 'boolean') client.meta.usbAuthorized = msg.usbAuthorized;
      if (typeof msg.focused === 'boolean') client.meta.focused = msg.focused;
      if (typeof msg.board === 'string') client.meta.board = msg.board;
      return;
    }

    if (msg.id !== undefined) {
      const key = String(msg.id);
      const pending = this.pending.get(key);
      if (pending) {
        this.pending.delete(key);
        clearTimeout(pending.timer);
        if (msg.error) {
          pending.reject(new Error(typeof msg.error === 'string' ? msg.error : JSON.stringify(msg.error)));
        } else {
          pending.resolve(msg.result);
        }
      }
    }
  }

  async forwardRequest(
    method: 'tools/list' | 'tools/call',
    params?: Record<string, unknown>,
    options?: { sessionId?: string; timeoutMs?: number }
  ): Promise<unknown> {
    const client = this.selectSession(options?.sessionId);
    if (!client) {
      throw new Error('No active Mambo IDE WebSocket session connected on 127.0.0.1:' + this.actualPort);
    }

    const reqId = `bridge-${this.nextReqSeq++}`;
    const timeoutMs = options?.timeoutMs ?? 60_000;

    return new Promise((resolveReq, rejectReq) => {
      const timer = setTimeout(() => {
        this.pending.delete(reqId);
        rejectReq(new Error(`Session ${client.meta.sessionId} timed out after ${timeoutMs}ms`));
      }, timeoutMs);
      this.pending.set(reqId, { resolve: resolveReq, reject: rejectReq, timer });
      client.sendText(JSON.stringify({ id: reqId, method, params }));
    });
  }
}

interface JsonRpcRequest {
  jsonrpc: '2.0';
  id?: string | number | null;
  method: string;
  params?: Record<string, unknown>;
}

/**
 * 标准 stdio MCP Server（JSON-RPC 2.0: initialize / tools/list / tools/call / resources/list / resources/read）
 * 自动兼容 Content-Length LSP Framing 与 NDJSON 两种 stdio 消息格式；所有日志严格输出 stderr。
 */
export class MamboStdioMcpServer {
  private framing: 'content-length' | 'ndjson' = 'ndjson';
  private rxBuf = Buffer.alloc(0);

  constructor(private readonly bridge: MamboWsBridge) {}

  async readSkillResource(): Promise<string> {
    const here = dirname(fileURLToPath(import.meta.url));
    const candidates = [
      resolve(here, '../../../../../skills/mambo/SKILL.md'),
      resolve(process.cwd(), 'skills/mambo/SKILL.md'),
      resolve(process.cwd(), 'Mambo/skills/mambo/SKILL.md'),
    ];
    for (const candidate of candidates) {
      try {
        return await readFile(candidate, 'utf8');
      } catch {
        // try next
      }
    }
    return MAMBO_SKILL_FALLBACK_TEXT;
  }

  async handleJsonRpc(req: JsonRpcRequest): Promise<Record<string, unknown> | null> {
    const id = req.id;
    // Notification (no id)
    if (id === undefined) {
      return null;
    }

    try {
      switch (req.method) {
        case 'initialize':
          return {
            jsonrpc: '2.0',
            id,
            result: {
              protocolVersion: '2024-11-05',
              capabilities: {
                tools: { listChanged: false },
                resources: { listChanged: false },
              },
              serverInfo: {
                name: 'mambo-cli-mcp',
                version: '1.0.0',
              },
            },
          };

        case 'ping':
          return { jsonrpc: '2.0', id, result: {} };

        case 'tools/list': {
          // 优先透传给在线会话；无在线会话时返回权威 27 工具目录
          try {
            const remote = (await this.bridge.forwardRequest('tools/list', undefined, {
              timeoutMs: 3000,
            })) as { tools?: unknown[] };
            if (Array.isArray(remote?.tools) && remote.tools.length > 0) {
              return { jsonrpc: '2.0', id, result: { tools: remote.tools } };
            }
          } catch {
            // fallback to canonical catalog
          }
          return { jsonrpc: '2.0', id, result: { tools: MAMBO_CLI_TOOLS } };
        }

        case 'tools/call': {
          const params = req.params ?? {};
          const name = String(params.name ?? '');
          const args = (params.arguments as Record<string, unknown>) ?? {};
          const sessionId =
            typeof params.sessionId === 'string'
              ? params.sessionId
              : typeof args.__sessionId === 'string'
                ? args.__sessionId
                : undefined;

          if (!MAMBO_CLI_TOOLS.some((t) => t.name === name)) {
            return {
              jsonrpc: '2.0',
              id,
              error: { code: -32602, message: `Unknown tool: ${name}` },
            };
          }

          try {
            const result = await this.bridge.forwardRequest(
              'tools/call',
              { name, arguments: args },
              { sessionId }
            );
            return { jsonrpc: '2.0', id, result };
          } catch (err) {
            return {
              jsonrpc: '2.0',
              id,
              result: {
                isError: true,
                content: [
                  {
                    type: 'text',
                    text: JSON.stringify(
                      {
                        error: err instanceof Error ? err.message : String(err),
                        hint: '请先打开 Mambo Web IDE 或 VS Code 扩展，并确保其连接到本机回环 WebSocket Bridge。',
                        sessions: this.bridge.listSessions(),
                      },
                      null,
                      2
                    ),
                  },
                ],
              },
            };
          }
        }

        case 'resources/list':
          return {
            jsonrpc: '2.0',
            id,
            result: {
              resources: [
                {
                  uri: MAMBO_SKILL_RESOURCE_URI,
                  name: 'Mambo Skill Contract',
                  description: 'Mambo Agentic Embedded workflow & safety rules (SKILL.md).',
                  mimeType: 'text/markdown',
                },
              ],
            },
          };

        case 'resources/read': {
          const uri = String(req.params?.uri ?? '');
          if (uri !== MAMBO_SKILL_RESOURCE_URI) {
            return {
              jsonrpc: '2.0',
              id,
              error: { code: -32002, message: `Resource not found: ${uri}` },
            };
          }
          const text = await this.readSkillResource();
          return {
            jsonrpc: '2.0',
            id,
            result: {
              contents: [{ uri, mimeType: 'text/markdown', text }],
            },
          };
        }

        default:
          return {
            jsonrpc: '2.0',
            id,
            error: { code: -32601, message: `Method not found: ${req.method}` },
          };
      }
    } catch (err) {
      return {
        jsonrpc: '2.0',
        id,
        error: { code: -32603, message: err instanceof Error ? err.message : String(err) },
      };
    }
  }

  private writeMessage(payload: Record<string, unknown>): void {
    const json = JSON.stringify(payload);
    if (this.framing === 'content-length') {
      const bytes = Buffer.from(json, 'utf8');
      process.stdout.write(`Content-Length: ${bytes.length}\r\n\r\n`);
      process.stdout.write(bytes);
    } else {
      process.stdout.write(`${json}\n`);
    }
  }

  private processBuffer(): void {
    while (this.rxBuf.length > 0) {
      const headPreview = this.rxBuf.subarray(0, Math.min(32, this.rxBuf.length)).toString('ascii');
      if (headPreview.toLowerCase().startsWith('content-length:')) {
        this.framing = 'content-length';
        const headerEnd = this.rxBuf.indexOf('\r\n\r\n');
        if (headerEnd === -1) return;
        const headerStr = this.rxBuf.subarray(0, headerEnd).toString('ascii');
        const m = /content-length:\s*(\d+)/i.exec(headerStr);
        if (!m) {
          this.rxBuf = this.rxBuf.subarray(headerEnd + 4);
          continue;
        }
        const len = Number(m[1]);
        const total = headerEnd + 4 + len;
        if (this.rxBuf.length < total) return;
        const body = this.rxBuf.subarray(headerEnd + 4, total).toString('utf8');
        this.rxBuf = this.rxBuf.subarray(total);
        this.dispatchRaw(body);
        continue;
      }

      const nl = this.rxBuf.indexOf('\n');
      if (nl === -1) return;
      const line = this.rxBuf.subarray(0, nl).toString('utf8').trim();
      this.rxBuf = this.rxBuf.subarray(nl + 1);
      if (line) {
        this.framing = 'ndjson';
        this.dispatchRaw(line);
      }
    }
  }

  private dispatchRaw(raw: string): void {
    let req: JsonRpcRequest;
    try {
      req = JSON.parse(raw) as JsonRpcRequest;
    } catch {
      this.writeMessage({
        jsonrpc: '2.0',
        id: null,
        error: { code: -32700, message: 'Parse error' },
      });
      return;
    }
    void this.handleJsonRpc(req).then((resp) => {
      if (resp) this.writeMessage(resp);
    });
  }

  async runStdio(): Promise<void> {
    const port = await this.bridge.start();
    process.stderr.write(
      `[mambo-cli] stdio MCP server ready; WS bridge listening on ws://127.0.0.1:${port}\n`
    );

    process.stdin.on('data', (chunk: Buffer) => {
      this.rxBuf = Buffer.concat([this.rxBuf, chunk]);
      this.processBuffer();
    });

    const shutdown = async () => {
      await this.bridge.stop();
      process.exit(0);
    };
    process.on('SIGINT', () => void shutdown());
    process.on('SIGTERM', () => void shutdown());
    process.stdin.on('end', () => void shutdown());
  }
}
