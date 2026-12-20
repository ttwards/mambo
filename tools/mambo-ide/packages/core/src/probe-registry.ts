// SPDX-License-Identifier: Apache-2.0
/**
 * 多探针序列号记忆与快速切换管理器（PR #7.2）
 *
 * 特性：
 * - 同时管理在线与历史已记忆的多台 WebUSB ST-Link 与 WebHID CMSIS-DAP 调试器
 * - 基于 (kind, vendorId, productId, serialNumber) 生成跨会话稳定 ID，断线重连后自动恢复别名与偏好板卡
 * - 按探针类型独立记录当前活跃探针与首选序列号（可直接透传给 requestStLinkUsbDevice({ preferredSerial })）
 * - 纯数据序列化（toJSON / fromJSON），零环境耦合，上层扩展可直接写入 VS Code globalState 或 localStorage
 */

export type ProbeKind = 'stlink' | 'cmsis-dap';

export interface KnownProbeInfo {
  id: string;
  kind: ProbeKind;
  serialNumber: string;
  productName: string;
  vendorId: number;
  productId: number;
  alias?: string;
  lastUsedAt: number;
  preferredBoard?: string;
  /** 当前是否检测到在线（运行时状态，不作为强约束持久化） */
  online?: boolean;
}

export interface DetectedProbeInput {
  id?: string;
  kind: ProbeKind;
  serialNumber?: string;
  productName?: string;
  vendorId: number;
  productId: number;
}

export interface ProbeRegistrySnapshot {
  version: 1;
  probes: KnownProbeInfo[];
  activeByKind: Partial<Record<ProbeKind, string>>;
}

export interface UpsertProbesOptions {
  /** 指定本次扫描覆盖的探针类型范围；未指定时视为全局全量扫描（ST-Link + CMSIS-DAP） */
  kinds?: readonly ProbeKind[];
  nowMs?: number;
}

function isValidProbeKind(value: unknown): value is ProbeKind {
  return value === 'stlink' || value === 'cmsis-dap';
}

function formatHex16(n: number): string {
  return (n & 0xffff).toString(16).padStart(4, '0');
}

export function buildProbeId(input: {
  kind: ProbeKind;
  vendorId: number;
  productId: number;
  serialNumber?: string;
  productName?: string;
}): string {
  const sn = (input.serialNumber ?? '').trim();
  const vid = formatHex16(input.vendorId);
  const pid = formatHex16(input.productId);
  if (sn) {
    return `${input.kind}:${vid}:${pid}:${sn}`;
  }
  const prod = (input.productName ?? 'default').trim().toLowerCase().replace(/\s+/g, '_') || 'default';
  return `${input.kind}:${vid}:${pid}:nosn:${prod}`;
}

/**
 * 格式化探针展示名称：优先显示 `别名 (SN: ...)`
 */
export function formatProbeLabel(
  probe: Pick<KnownProbeInfo, 'alias' | 'productName' | 'serialNumber' | 'kind'>
): string {
  const alias = probe.alias?.trim();
  const sn = probe.serialNumber.trim();
  const product = probe.productName.trim() || (probe.kind === 'stlink' ? 'ST-Link' : 'CMSIS-DAP');

  if (alias) {
    return sn ? `${alias} (SN: ${sn})` : `${alias} (${product})`;
  }
  return sn ? `${product} (SN: ${sn})` : product;
}

function cloneProbe(probe: KnownProbeInfo): KnownProbeInfo {
  const out: KnownProbeInfo = {
    id: probe.id,
    kind: probe.kind,
    serialNumber: probe.serialNumber,
    productName: probe.productName,
    vendorId: probe.vendorId,
    productId: probe.productId,
    lastUsedAt: probe.lastUsedAt,
  };
  if (probe.alias !== undefined) out.alias = probe.alias;
  if (probe.preferredBoard !== undefined) out.preferredBoard = probe.preferredBoard;
  if (probe.online !== undefined) out.online = probe.online;
  return out;
}

export class ProbeRegistry {
  private readonly probes = new Map<string, KnownProbeInfo>();
  private readonly activeByKind: Partial<Record<ProbeKind, string>> = {};

  constructor(initial?: ProbeRegistrySnapshot) {
    if (initial) {
      this.loadSnapshot(initial);
    }
  }

  private loadSnapshot(snapshot: ProbeRegistrySnapshot): void {
    this.probes.clear();
    delete this.activeByKind.stlink;
    delete this.activeByKind['cmsis-dap'];

    if (Array.isArray(snapshot.probes)) {
      for (const item of snapshot.probes) {
        if (!item || typeof item !== 'object') continue;
        if (!isValidProbeKind(item.kind)) continue;
        const vid = Number(item.vendorId);
        const pid = Number(item.productId);
        if (!Number.isFinite(vid) || !Number.isFinite(pid)) continue;

        const serialNumber = typeof item.serialNumber === 'string' ? item.serialNumber.trim() : '';
        const productName =
          typeof item.productName === 'string' && item.productName.trim()
            ? item.productName.trim()
            : item.kind === 'stlink'
              ? `ST-Link (0x${formatHex16(pid)})`
              : `CMSIS-DAP (0x${formatHex16(pid)})`;
        const id =
          typeof item.id === 'string' && item.id.trim()
            ? item.id.trim()
            : buildProbeId({ kind: item.kind, vendorId: vid, productId: pid, serialNumber, productName });

        const info: KnownProbeInfo = {
          id,
          kind: item.kind,
          serialNumber,
          productName,
          vendorId: vid & 0xffff,
          productId: pid & 0xffff,
          lastUsedAt: typeof item.lastUsedAt === 'number' && Number.isFinite(item.lastUsedAt) ? item.lastUsedAt : 0,
          online: false,
        };
        if (typeof item.alias === 'string' && item.alias.trim()) {
          info.alias = item.alias.trim();
        }
        if (typeof item.preferredBoard === 'string' && item.preferredBoard.trim()) {
          info.preferredBoard = item.preferredBoard.trim();
        }
        this.probes.set(id, info);
      }
    }

    if (snapshot.activeByKind && typeof snapshot.activeByKind === 'object') {
      for (const kind of ['stlink', 'cmsis-dap'] as const) {
        const activeId = snapshot.activeByKind[kind];
        if (typeof activeId === 'string') {
          const target = this.probes.get(activeId);
          if (target && target.kind === kind) {
            this.activeByKind[kind] = activeId;
          }
        }
      }
    }
  }

  /** 导出无环境耦合的持久化 JSON 快照（可直接存入 VS Code globalState / localStorage） */
  public toJSON(): ProbeRegistrySnapshot {
    const probes: KnownProbeInfo[] = [];
    for (const p of this.probes.values()) {
      const persisted: KnownProbeInfo = {
        id: p.id,
        kind: p.kind,
        serialNumber: p.serialNumber,
        productName: p.productName,
        vendorId: p.vendorId,
        productId: p.productId,
        lastUsedAt: p.lastUsedAt,
      };
      if (p.alias) persisted.alias = p.alias;
      if (p.preferredBoard) persisted.preferredBoard = p.preferredBoard;
      probes.push(persisted);
    }
    probes.sort((a, b) => b.lastUsedAt - a.lastUsedAt || a.id.localeCompare(b.id));

    const activeByKind: Partial<Record<ProbeKind, string>> = {};
    if (this.activeByKind.stlink) activeByKind.stlink = this.activeByKind.stlink;
    if (this.activeByKind['cmsis-dap']) activeByKind['cmsis-dap'] = this.activeByKind['cmsis-dap'];

    return {
      version: 1,
      probes,
      activeByKind,
    };
  }

  /** 从 JSON 字符串或快照对象恢复探针注册表；输入损坏时安全返回空注册表 */
  public static fromJSON(raw: unknown): ProbeRegistry {
    if (!raw) return new ProbeRegistry();
    let parsed: unknown = raw;
    if (typeof raw === 'string') {
      try {
        parsed = JSON.parse(raw);
      } catch {
        return new ProbeRegistry();
      }
    }
    if (!parsed || typeof parsed !== 'object') {
      return new ProbeRegistry();
    }
    const obj = parsed as Partial<ProbeRegistrySnapshot>;
    if (obj.version !== undefined && obj.version !== 1) {
      return new ProbeRegistry();
    }
    return new ProbeRegistry({
      version: 1,
      probes: Array.isArray(obj.probes) ? obj.probes : [],
      activeByKind: obj.activeByKind && typeof obj.activeByKind === 'object' ? obj.activeByKind : {},
    });
  }

  private findExistingForDetected(input: DetectedProbeInput, candidateId: string): KnownProbeInfo | undefined {
    const byId = this.probes.get(candidateId);
    if (byId) return byId;
    const sn = (input.serialNumber ?? '').trim();
    if (sn) {
      for (const p of this.probes.values()) {
        if (p.kind === input.kind && p.serialNumber === sn) {
          return p;
        }
      }
    }
    return undefined;
  }

  /**
   * 合并当前检测到的在线探针列表（支持多台 ST-Link 与 CMSIS-DAP 同时在线）
   */
  public upsertDetectedProbes(
    detected: readonly DetectedProbeInput[],
    options?: UpsertProbesOptions
  ): KnownProbeInfo[] {
    const now = options?.nowMs ?? Date.now();
    const scopedKinds =
      options?.kinds && options.kinds.length > 0 ? new Set<ProbeKind>(options.kinds) : null;

    // 将范围内的旧记录先标记为离线，随后对本次检出的设备重新置为在线
    for (const p of this.probes.values()) {
      if (!scopedKinds || scopedKinds.has(p.kind)) {
        p.online = false;
      }
    }

    const firstOnlineByKind: Partial<Record<ProbeKind, string>> = {};

    for (const item of detected) {
      if (!isValidProbeKind(item.kind)) continue;
      const serialNumber = (item.serialNumber ?? '').trim();
      const productName =
        item.productName?.trim() ||
        (item.kind === 'stlink'
          ? `ST-Link (0x${formatHex16(item.productId)})`
          : `CMSIS-DAP (0x${formatHex16(item.productId)})`);
      const id =
        item.id?.trim() ||
        buildProbeId({
          kind: item.kind,
          vendorId: item.vendorId,
          productId: item.productId,
          serialNumber,
          productName,
        });

      const existing = this.findExistingForDetected(item, id);
      if (existing) {
        existing.productName = productName;
        existing.vendorId = item.vendorId & 0xffff;
        existing.productId = item.productId & 0xffff;
        if (serialNumber) existing.serialNumber = serialNumber;
        existing.online = true;
        if (!firstOnlineByKind[item.kind]) {
          firstOnlineByKind[item.kind] = existing.id;
        }
      } else {
        const created: KnownProbeInfo = {
          id,
          kind: item.kind,
          serialNumber,
          productName,
          vendorId: item.vendorId & 0xffff,
          productId: item.productId & 0xffff,
          lastUsedAt: now,
          online: true,
        };
        this.probes.set(id, created);
        if (!firstOnlineByKind[item.kind]) {
          firstOnlineByKind[item.kind] = id;
        }
      }
    }

    // 若某类探针尚未选定活跃项，自动选定首个在线探针
    for (const kind of ['stlink', 'cmsis-dap'] as const) {
      if (!this.activeByKind[kind] && firstOnlineByKind[kind]) {
        this.activeByKind[kind] = firstOnlineByKind[kind];
      }
    }

    return this.listProbes();
  }

  public setAlias(probeId: string, alias: string): KnownProbeInfo | undefined {
    const probe = this.probes.get(probeId);
    if (!probe) return undefined;
    const trimmed = alias.trim();
    if (!trimmed) {
      delete probe.alias;
    } else {
      probe.alias = trimmed;
    }
    return cloneProbe(probe);
  }

  public removeAlias(probeId: string): KnownProbeInfo | undefined {
    const probe = this.probes.get(probeId);
    if (!probe) return undefined;
    delete probe.alias;
    return cloneProbe(probe);
  }

  public setPreferredBoard(probeId: string, board: string | undefined): KnownProbeInfo | undefined {
    const probe = this.probes.get(probeId);
    if (!probe) return undefined;
    const trimmed = board?.trim();
    if (!trimmed) {
      delete probe.preferredBoard;
    } else {
      probe.preferredBoard = trimmed;
    }
    return cloneProbe(probe);
  }

  public selectActiveProbe(kind: ProbeKind, probeId: string, nowMs = Date.now()): KnownProbeInfo {
    const probe = this.probes.get(probeId);
    if (!probe) {
      throw new Error(`未找到探针记录: ${probeId}`);
    }
    if (probe.kind !== kind) {
      throw new Error(`探针类型不匹配：${probeId} 属于 "${probe.kind}"，无法选作 "${kind}" 活跃探针`);
    }
    this.activeByKind[kind] = probe.id;
    probe.lastUsedAt = nowMs;
    return cloneProbe(probe);
  }

  public getActiveProbe(kind: ProbeKind): KnownProbeInfo | undefined {
    const id = this.activeByKind[kind];
    if (!id) return undefined;
    const probe = this.probes.get(id);
    if (!probe || probe.kind !== kind) return undefined;
    return cloneProbe(probe);
  }

  public getPreferredSerial(kind: ProbeKind): string | undefined {
    const active = this.getActiveProbe(kind);
    if (active?.serialNumber) return active.serialNumber;
    const fallbackOnline = this.listProbes({ kind, onlineOnly: true }).find((p) => p.serialNumber);
    return fallbackOnline?.serialNumber || undefined;
  }

  public getProbe(probeId: string): KnownProbeInfo | undefined {
    const probe = this.probes.get(probeId);
    return probe ? cloneProbe(probe) : undefined;
  }

  public removeProbe(probeId: string): boolean {
    const probe = this.probes.get(probeId);
    if (!probe) return false;
    this.probes.delete(probeId);
    if (this.activeByKind[probe.kind] === probeId) {
      delete this.activeByKind[probe.kind];
    }
    return true;
  }

  public listProbes(filter?: { kind?: ProbeKind; onlineOnly?: boolean }): KnownProbeInfo[] {
    const out: KnownProbeInfo[] = [];
    for (const p of this.probes.values()) {
      if (filter?.kind && p.kind !== filter.kind) continue;
      if (filter?.onlineOnly && !p.online) continue;
      out.push(cloneProbe(p));
    }
    out.sort((a, b) => {
      const onlineDiff = Number(Boolean(b.online)) - Number(Boolean(a.online));
      if (onlineDiff !== 0) return onlineDiff;
      const usedDiff = b.lastUsedAt - a.lastUsedAt;
      if (usedDiff !== 0) return usedDiff;
      return a.id.localeCompare(b.id);
    });
    return out;
  }

  public formatProbeLabel(
    probe: Pick<KnownProbeInfo, 'alias' | 'productName' | 'serialNumber' | 'kind'>
  ): string {
    return formatProbeLabel(probe);
  }
}
