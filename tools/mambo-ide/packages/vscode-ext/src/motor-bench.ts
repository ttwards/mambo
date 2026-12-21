// SPDX-License-Identifier: Apache-2.0
import type { SwdTraceTransport } from '../../core/src/swd-profiler.ts';

export const benchTargets = [
  { board: 'dm_mc02', runner: 'cmsis-dap' },
  { board: 'robomaster_board_c', runner: 'stlink' },
] as const;

export type BenchTarget = typeof benchTargets[number];
export const benchApp = 'samples/motor/bench';
const labels = ['M3508 转子 rpm', 'M2006 转子 rpm', '达妙速度原码 (12 bit)', '高擎 rpm'];

export function decodeSnapshot(data: Uint8Array, board: BenchTarget['board']) {
  if (data.length !== 60) throw new Error('台架快照长度异常');
  const view = new DataView(data.buffer, data.byteOffset, data.length);
  const seq = view.getUint32(0, true);
  if (!seq || seq !== view.getUint32(56, true)) return;
  const signature = view.getUint32(4, true);
  if ((signature & ~7) !== (board === 'dm_mc02' ? 0x4d420110 : 0x4d420100)) {
    throw new Error('台架固件版本或板型不匹配');
  }
  const channels = labels.slice(0, board === 'dm_mc02' ? 4 : 3).map((label, i) => {
    const offset = 8 + i * 12;
    const raw = view.getInt32(offset + 8, true);
    return {
      label, ready: !!(signature & [1, 1, 2, 4][i]),
      count: view.getUint32(offset, true),
      interval: view.getUint32(offset + 4, true),
      speed: i === 3 ? raw * 60 / 4000 : raw,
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
  clock = () => performance.now()
): Promise<string> {
  const durations: number[] = [];
  const snapshots: NonNullable<ReturnType<typeof decodeSnapshot>>[] = [];
  const begin = clock();
  while (clock() - begin < 3000 && durations.length < 4096) {
    if (cancelled()) throw new Error('已取消测试');
    const start = clock();
    const bytes = await probe.readMemory(address, 60);
    durations.push(clock() - start);
    const snap = decodeSnapshot(bytes, board);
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
    '', '| 反馈 | 新帧 | 最近帧间隔 µs | 末值 | 趋势 |', '|---|---:|---:|---:|---|',
  ];
  last.channels.forEach((ch, i) => {
    const delta = ch.count - first.channels[i].count;
    const active = ch.ready && delta > 0;
    const values = snapshots.map(s => s.channels[i]).filter(c => c.count > first.channels[i].count);
    const points = values.filter((_, n) => n % Math.ceil(values.length / 32) === 0);
    lines.push('| ' + [ch.label, ch.ready ? delta : 'CAN 未就绪', active && delta >= 2 ? ch.interval : '—',
      active ? ch.speed.toFixed(2) : '未验证', active ? trace(points.map(c => c.speed)) : '—'].join(' | ') + ' |');
  });
  return lines.join('\n');
}
