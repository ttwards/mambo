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

const phases = ['等待两个触点断开', '等待安全许可', '等待持续按住运行', '使能确认', '空载起转',
  '加载测量', '撤载停转', '已结束', '故障锁定'];
const faults = ['无', 'GPIO 或 CAN 初始化失败', '许可或运行触点断开', 'CAN 发送异常', '反馈超时',
  'DM 状态异常', '过温', '起动前未静止或零偏过大', '超速或扭矩超限', '方向异常', '轴速不一致',
  '未达到起转或加载条件', '控制周期超时', '未确认停转', '未检测到负载响应'];

export function decodePair(bytes: Uint8Array) {
  if (bytes.byteLength !== 60) throw new Error('双轴记录长度异常');
  const v = new DataView(bytes.buffer, bytes.byteOffset, 60);
  const u = (i: number) => v.getUint32(i, true);
  const i16 = (i: number) => v.getInt16(i, true);
  if (u(4) !== 0x43415801 || !phases[u(8)] || !faults[u(12)]) throw new Error('请核对双轴固件版本和探针');
  if (!u(0) || u(0) !== u(56)) return;
  const status = phases[u(8)] + (u(12) ? ' · ' + faults[u(12)] : '');
  const delay = (i: number) => u(i) ? u(i) + ' ms' : '未测';
  const live = 'DM ' + i16(20) / 10 + ' / GM ' + i16(22) / 10 + ' rpm';
  const lines = [
    '## 同轴测试 · ' + status,
    'DM4310 目标 +12 rpm，GM6020 负载 0.040 N·m。以 DM 为正向，GM 同轴值取反。',
    '起转响应（达到 3 rpm） DM ' + delay(28) + ' / GM ' + delay(32) +
      '。负载响应（增加 0.020 N·m） ' + delay(36) + '。',
    '以上为主控指令生成至收到反馈的间隔。轴速差峰值 ' + u(52) / 10 + ' rpm。',
  ];
  if (u(8) === 7 && u(40)) {
    lines.push('加载末 500 ms 均值，共 ' + u(40) + ' 个控制周期。',
      ['| 电机 | 本地 rpm | 同轴 rpm | 同轴扭矩 N·m |', '|---|---:|---:|---:|',
        '| DM4310 | ' + i16(44) / 10 + ' | ' + i16(44) / 10 + ' | ' + i16(48) / 1000 + ' |',
        '| GM6020 | ' + i16(46) / 10 + ' | ' + -i16(46) / 10 + ' | ' + -i16(50) / 1000 + ' |'].join('\n'),
      'GM 扭矩按反馈电流估算。完成流程不代表精度达标。');
  } else {
    lines.push('未完成完整加载测量。请现场确认动力已切断并检查台架。');
  }
  return { seq: u(0), status, live, ended: u(8) >= 7, text: lines.join('\n\n') };
}

export async function observePair(probe: Pick<SwdTraceTransport, 'readMemory'>, address: number,
  cancelled: () => boolean, update: (message: string) => void) {
  const begin = performance.now();
  let last = 0, changed = begin;
  while (performance.now() - begin < 90000) {
    if (cancelled()) throw new Error('已取消监测，现场松开运行并断开动力');
    const r = decodePair(await probe.readMemory(address, 60));
    if (r && r.seq !== last) {
      if (last && r.seq < last) throw new Error('主控已复位，请重新核验');
      changed = performance.now();
      if (last && r.ended) return r.text;
      last = r.seq;
      update(r.status + ' · ' + r.live + ' · 取消仅停止监测');
    }
    if (performance.now() - changed > 1000) throw new Error('主控心跳异常，请现场停机');
    await new Promise(resolve => setTimeout(resolve, 80));
  }
  throw new Error('监测超时，请现场松开运行并断开动力。可重新读取记录');
}
