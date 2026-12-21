// SPDX-License-Identifier: Apache-2.0
import type { SwdTraceTransport } from '../../core/src/swd-profiler.ts';

export const benchTargets = [
  { board: 'dm_mc02', runner: 'cmsis-dap' },
  { board: 'robomaster_board_c', runner: 'stlink' },
] as const;

export type BenchTarget = typeof benchTargets[number];
export const benchApp = 'samples/motor/bench';
export const defaultLimits = { position: 12.5, velocity: 30, torque: 10 };

export function parseLimits(input: string) {
  const parts = input.split(/[,，]/).map(Number);
  if (parts.length !== 3 || parts.some(n => !Number.isFinite(n) || n <= 0)) return;
  const [position, velocity, torque] = parts;
  return { position, velocity, torque };
}

function feedback(data: Uint8Array, index: number, limits: typeof defaultLimits) {
  const view = new DataView(data.buffer, data.byteOffset, 8);
  if (index === 0) {
    const angle = view.getUint16(0);
    const current = view.getInt16(4);
    return {
      speed: view.getInt16(2),
      torque: current * 0.00010986, // GM6020_CURRENT2TORQUE in dji_ratios.h
      detail: '角度 ' + angle + ' (' + (angle * 360 / 8192).toFixed(2) + '°)，电流原码 ' +
        current + '，温度 ' + data[6] + ' °C',
    };
  }
  const position = (2 * view.getUint16(1) / 65535 - 1) * limits.position;
  const velocity = (2 * (view.getUint16(3) >> 4) / 4095 - 1) * limits.velocity;
  const torque = (2 * (view.getUint16(4) & 4095) / 4095 - 1) * limits.torque;
  const state = data[0] >> 4;
  const status = state === 0 ? '未使能' : state === 1 ? '已使能' :
    (state >= 8 ? '故障' : '未知状态') + ' 0x' + state.toString(16);
  return {
    speed: velocity * 30 / Math.PI, torque,
    detail: status + '，位置 ' + position.toFixed(4) + ' rad，速度 ' + velocity.toFixed(3) +
      ' rad/s，MOS / 转子 ' + data[6] + ' / ' + data[7] + ' °C',
  };
}

export function decodeSnapshot(data: Uint8Array, board: BenchTarget['board'], limits = defaultLimits) {
  if (data.length !== 60) throw new Error('台架快照长度异常');
  const view = new DataView(data.buffer, data.byteOffset, data.length);
  const seq = view.getUint32(0, true);
  if (!seq || seq !== view.getUint32(56, true)) return;
  const signature = view.getUint32(4, true);
  if ((signature & ~3) !== (board === 'dm_mc02' ? 0x4d420210 : 0x4d420200)) {
    throw new Error('台架固件版本或板型不匹配');
  }
  const channels = ['CAN1 GM6020 估算', 'CAN2 DM4310 反馈'].map((label, i) => {
    const offset = 8 + i * 24;
    const raw = data.slice(offset + 16, offset + 24);
    return {
      label, ready: !!(signature & (1 << i)),
      count: view.getUint32(offset, true),
      interval: view.getUint32(offset + 4, true),
      received: view.getUint32(offset + 8, true),
      age: view.getUint32(offset + 12, true),
      raw, ...feedback(raw, i, limits),
    };
  });
  return { seq, channels };
}

function trace(samples: number[]): string {
  if (!samples.length) return '—';
  const min = Math.min(...samples);
  const range = Math.max(...samples) - min;
  return samples.map(v => '▁▂▃▄▅▆▇█'[Math.round((v - min) * 7 / (range || 1))]).join('');
}

export async function benchmark(
  probe: Pick<SwdTraceTransport, 'readMemory'>,
  address: number,
  board: BenchTarget['board'],
  cancelled: () => boolean,
  clock = () => performance.now(),
  limits = defaultLimits
): Promise<string> {
  const durations: number[] = [];
  const snapshots: NonNullable<ReturnType<typeof decodeSnapshot>>[] = [];
  const begin = clock();
  while (clock() - begin < 3000 && durations.length < 4096) {
    if (cancelled()) throw new Error('已取消测试');
    const start = clock();
    const bytes = await probe.readMemory(address, 60);
    durations.push(clock() - start);
    const snap = decodeSnapshot(bytes, board, limits);
    if (snap) snapshots.push(snap);
  }
  const elapsed = clock() - begin;
  const first = snapshots[0];
  const last = snapshots.at(-1);
  if (!first || !last || last.seq <= first.seq) throw new Error('固件心跳未推进，请检查复位、缓存或固件版本');
  durations.sort((a, b) => a - b);
  const percentile = (p: number) => durations[Math.ceil(p * durations.length) - 1].toFixed(2);
  const lines = [
    '60 B 读取往返 p50 / p95 / p99 (ms)  ' + [0.5, 0.95, 0.99].map(percentile).join(' / '),
    '有效快照 ' + snapshots.length + '/' + durations.length + '，' +
      (1000 * snapshots.length / elapsed).toFixed(1) + ' Hz，含重复心跳。未执行电机动作。',
    '', '| 扭矩来源 | 新帧 | 最近帧间隔 µs | rpm | N·m | 末帧年龄 ms |',
    '|---|---:|---:|---:|---:|---:|',
  ];
  const details: string[] = [];
  const points = Math.min(32, snapshots.length);
  const sampled = Array.from({ length: points }, (_, i) =>
    snapshots[Math.round(i * (snapshots.length - 1) / (points - 1))]);
  last.channels.forEach((ch, i) => {
    const initial = first.channels[i].count;
    const delta = (ch.count - initial) >>> 0;
    const reason = !ch.ready ? 'CAN 未就绪' : !delta ? '无新增帧' : ch.age > 100 ? '反馈超时' : '';
    lines.push('| ' + [ch.label, ch.ready ? delta : '—', delta >= 2 ? ch.interval : '—',
      reason || ch.speed.toFixed(2), reason ? '—' : ch.torque.toFixed(4), delta ? ch.age : '—'].join(' | ') + ' |');
    if (!ch.ready || !delta) return;
    const samples = sampled.map(s => s.channels[i]);
    const trend = (key: 'speed' | 'torque') => {
      const values = samples.map(c => c.count !== initial && c.age <= 100 ? c[key] : undefined);
      const bars = trace(values.filter((v): v is number => v !== undefined));
      let n = 0;
      return values.map(v => v === undefined ? '·' : bars[n++]).join('');
    };
    details.push('', '- ' + ch.label + '，末帧 @' + ch.received + ' ms，' + ch.detail +
      '，原始帧 ' + Array.from(ch.raw, b => b.toString(16).padStart(2, '0')).join(' '),
      '  - rpm ' + trend('speed') + ' / N·m ' + trend('torque'));
  });
  lines.push(...details, '', '趋势按同板快照顺序对齐，各行独立缩放。· 表示无新帧或帧龄超过 100 ms。');
  return lines.join('\n');
}
