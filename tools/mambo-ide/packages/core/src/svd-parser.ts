// SPDX-License-Identifier: Apache-2.0

/**
 * 零依赖高性能 CMSIS-SVD 1.1 解析器。
 *
 * 特性：
 * - 单遍索引扫描（无通用 XML DOM 开销），可在浏览器、Web Worker 和 Node 中毫秒级解析 4MB 级 SVD 文件
 * - 支持 `<peripheral derivedFrom="...">` 继承与绝对地址重算（支持乱序与链式继承）
 * - 支持任意层级 `<cluster>` 嵌套及 `<dim>/<dimIncrement>/<dimIndex>` 寄存器/位域数组展开（含 `%s` 占位替换）
 * - 支持位域定位全部三种写法：`<bitOffset>`+`<bitWidth>`、`<lsb>`+`<msb>`、`<bitRange>[msb:lsb]</bitRange>`
 * - 支持 `<enumeratedValues>` 及其 `derivedFrom` 引用（含自闭合标签）
 * - 支持 `0x`/`0X`、`0b`/`0B`、`#` 二进制与十进制数值解析
 */

export interface SvdEnumeratedValue {
  name: string;
  value: number;
  description?: string;
}

export interface SvdField {
  name: string;
  description: string;
  bitOffset: number;
  bitWidth: number;
  access?: string;
  enumeratedValues?: SvdEnumeratedValue[];
}

export interface SvdRegister {
  name: string;
  displayName?: string;
  description: string;
  addressOffset: number;
  address: number;
  size: number;
  access: string;
  resetValue: number;
  fields: SvdField[];
}

export interface SvdPeripheral {
  name: string;
  groupName: string;
  description: string;
  baseAddress: number;
  registers: SvdRegister[];
}

export interface SvdDevice {
  name: string;
  description: string;
  cpuName?: string;
  peripherals: SvdPeripheral[];
}

export type SvdValueFormat = 'hex' | 'bin' | 'dec';

// ==================== 内部原始解析节点 ====================

interface RawEnumeratedValue {
  name: string;
  description?: string;
  value?: number;
  isDefault?: boolean;
}

interface RawEnumeratedValues {
  name?: string;
  usage?: string;
  derivedFrom?: string;
  values: RawEnumeratedValue[];
}

interface RawField {
  name: string;
  description: string;
  derivedFrom?: string;
  bitOffset?: number;
  bitWidth?: number;
  lsb?: number;
  msb?: number;
  bitRange?: string;
  access?: string;
  dim?: number;
  dimIncrement?: number;
  dimIndex?: string;
  enumGroups: RawEnumeratedValues[];
}

interface RawRegister {
  name: string;
  displayName?: string;
  description: string;
  derivedFrom?: string;
  addressOffset: number;
  size?: number;
  access?: string;
  resetValue?: number;
  dim?: number;
  dimIncrement?: number;
  dimIndex?: string;
  fields: RawField[];
}

interface RawCluster {
  name: string;
  description: string;
  derivedFrom?: string;
  addressOffset: number;
  size?: number;
  access?: string;
  resetValue?: number;
  dim?: number;
  dimIncrement?: number;
  dimIndex?: string;
  registers: RawRegister[];
  clusters: RawCluster[];
}

interface RawPeripheral {
  name: string;
  groupName?: string;
  description?: string;
  derivedFrom?: string;
  baseAddress: number;
  size?: number;
  access?: string;
  resetValue?: number;
  prependToName?: string;
  appendToName?: string;
  registers: RawRegister[];
  clusters: RawCluster[];
}

interface InheritedDefaults {
  size: number;
  access: string;
  resetValue: number;
}

type FrameKind =
  | 'root'
  | 'device'
  | 'cpu'
  | 'peripherals'
  | 'peripheral'
  | 'registers'
  | 'cluster'
  | 'register'
  | 'fields'
  | 'field'
  | 'enumeratedValues'
  | 'enumeratedValue'
  | 'leaf'
  | 'ignored';

interface StackFrame {
  kind: FrameKind;
  tag: string;
  text: string;
  peripheral?: RawPeripheral;
  cluster?: RawCluster;
  register?: RawRegister;
  field?: RawField;
  enumGroup?: RawEnumeratedValues;
  enumVal?: RawEnumeratedValue;
}

const LEAF_TAGS = new Set<string>([
  'name',
  'displayName',
  'groupName',
  'description',
  'baseAddress',
  'addressOffset',
  'size',
  'access',
  'resetValue',
  'bitOffset',
  'bitWidth',
  'lsb',
  'msb',
  'bitRange',
  'dim',
  'dimIncrement',
  'dimIndex',
  'value',
  'usage',
  'isDefault',
  'prependToName',
  'appendToName',
]);

const IGNORED_CONTAINERS = new Set<string>([
  'interrupt',
  'addressBlock',
  'writeConstraint',
  'modifiedWriteValues',
  'readAction',
]);

// ==================== 数值与文本辅助函数 ====================

/**
 * 解析 CMSIS-SVD 数值字面量：
 * - 十六进制：`0x...` / `0X...`
 * - 二进制：`0b...` / `0B...` / `#...`
 * - 十进制：`123` / `+123`
 * 若包含 `#` 二进制通配符（如 `#1x0`）或非法格式，返回 `NaN`。
 */
export function parseSvdNumber(raw: string): number {
  const cleaned = raw.trim().replace(/_/g, '');
  if (!cleaned) return Number.NaN;

  if (cleaned.startsWith('0x') || cleaned.startsWith('0X')) {
    const hex = cleaned.slice(2);
    if (!/^[0-9a-fA-F]+$/.test(hex)) return Number.NaN;
    return Number.parseInt(hex, 16);
  }

  if (cleaned.startsWith('0b') || cleaned.startsWith('0B')) {
    const bin = cleaned.slice(2);
    if (!/^[01]+$/.test(bin)) return Number.NaN;
    return Number.parseInt(bin, 2);
  }

  if (cleaned.startsWith('#')) {
    const bin = cleaned.slice(1);
    if (!/^[01]+$/.test(bin)) return Number.NaN;
    return Number.parseInt(bin, 2);
  }

  if (/^[+-]?\d+$/.test(cleaned)) {
    return Number.parseInt(cleaned, 10);
  }

  return Number.NaN;
}

function decodeXmlEntities(text: string): string {
  if (!text.includes('&')) return text;
  return text.replace(/&(#x[0-9a-fA-F]+|#\d+|amp|lt|gt|quot|apos);/g, (match, entity: string) => {
    switch (entity) {
      case 'amp':
        return '&';
      case 'lt':
        return '<';
      case 'gt':
        return '>';
      case 'quot':
        return '"';
      case 'apos':
        return "'";
      default:
        if (entity.startsWith('#x') || entity.startsWith('#X')) {
          const code = Number.parseInt(entity.slice(2), 16);
          return Number.isFinite(code) ? String.fromCodePoint(code) : match;
        }
        if (entity.startsWith('#')) {
          const code = Number.parseInt(entity.slice(1), 10);
          return Number.isFinite(code) ? String.fromCodePoint(code) : match;
        }
        return match;
    }
  });
}

function normalizeDescription(text: string): string {
  const trimmed = text.trim();
  if (!trimmed) return '';
  const decoded = decodeXmlEntities(trimmed);
  if (!/[\r\n\t]| {2}/.test(decoded)) return decoded;
  return decoded.replace(/\s+/g, ' ').trim();
}

function extractDerivedFromAttr(xml: string, attrStart: number, attrEnd: number): string | undefined {
  if (attrStart >= attrEnd) return undefined;
  const keyIdx = xml.indexOf('derivedFrom', attrStart);
  if (keyIdx < 0 || keyIdx >= attrEnd) return undefined;

  let p = keyIdx + 'derivedFrom'.length;
  while (p < attrEnd && isXmlWhitespace(xml.charCodeAt(p))) p++;
  if (p >= attrEnd || xml.charCodeAt(p) !== 61 /* '=' */) return undefined;
  p++;
  while (p < attrEnd && isXmlWhitespace(xml.charCodeAt(p))) p++;
  if (p >= attrEnd) return undefined;

  const quote = xml.charCodeAt(p);
  if (quote !== 34 /* '"' */ && quote !== 39 /* "'" */) return undefined;
  const valStart = p + 1;
  const valEnd = xml.indexOf(quote === 34 ? '"' : "'", valStart);
  if (valEnd < 0 || valEnd > attrEnd) return undefined;
  const raw = xml.slice(valStart, valEnd).trim();
  return raw ? decodeXmlEntities(raw) : undefined;
}

function isXmlWhitespace(code: number): boolean {
  return code === 32 || code === 9 || code === 10 || code === 13;
}

// ==================== dim / bitRange / 继承展开 ====================

function expandDimIndex(dim: number, dimIndex?: string): string[] {
  if (dim <= 0) return [];
  if (dimIndex) {
    const trimmed = dimIndex.trim();
    if (trimmed.includes(',')) {
      const parts = trimmed
        .split(',')
        .map((s) => s.trim())
        .filter((s) => s.length > 0);
      if (parts.length >= dim) return parts.slice(0, dim);
      for (let i = parts.length; i < dim; i++) parts.push(String(i));
      return parts;
    }

    const numRange = trimmed.match(/^(\d+)\s*-\s*(\d+)$/);
    if (numRange) {
      const start = Number.parseInt(numRange[1], 10);
      const end = Number.parseInt(numRange[2], 10);
      const step = start <= end ? 1 : -1;
      const out: string[] = [];
      for (let v = start; out.length < dim; v += step) {
        out.push(String(v));
        if (v === end) break;
      }
      while (out.length < dim) out.push(String(out.length));
      return out;
    }

    const alphaRange = trimmed.match(/^([A-Za-z])\s*-\s*([A-Za-z])$/);
    if (alphaRange) {
      const start = alphaRange[1].charCodeAt(0);
      const end = alphaRange[2].charCodeAt(0);
      const step = start <= end ? 1 : -1;
      const out: string[] = [];
      for (let c = start; out.length < dim; c += step) {
        out.push(String.fromCharCode(c));
        if (c === end) break;
      }
      while (out.length < dim) out.push(String(out.length));
      return out;
    }
  }

  const out: string[] = [];
  for (let i = 0; i < dim; i++) out.push(String(i));
  return out;
}

function substituteDimName(template: string, indexToken: string): string {
  if (template.includes('%s')) {
    return template.replace(/%s/g, indexToken);
  }
  return `${template}${indexToken}`;
}

function resolveBitPosition(raw: RawField): { bitOffset: number; bitWidth: number } {
  if (raw.bitOffset !== undefined && raw.bitWidth !== undefined) {
    return { bitOffset: raw.bitOffset, bitWidth: raw.bitWidth };
  }
  if (raw.lsb !== undefined && raw.msb !== undefined) {
    const lsb = Math.min(raw.lsb, raw.msb);
    const msb = Math.max(raw.lsb, raw.msb);
    return { bitOffset: lsb, bitWidth: msb - lsb + 1 };
  }
  if (raw.bitRange) {
    const m = raw.bitRange.match(/\[\s*(\d+)\s*:\s*(\d+)\s*\]/);
    if (m) {
      const a = Number.parseInt(m[1], 10);
      const b = Number.parseInt(m[2], 10);
      const lsb = Math.min(a, b);
      const msb = Math.max(a, b);
      return { bitOffset: lsb, bitWidth: msb - lsb + 1 };
    }
  }
  return {
    bitOffset: raw.bitOffset ?? raw.lsb ?? 0,
    bitWidth: raw.bitWidth ?? 1,
  };
}

function buildEnumList(rawGroup: RawEnumeratedValues): SvdEnumeratedValue[] {
  const out: SvdEnumeratedValue[] = [];
  for (const item of rawGroup.values) {
    if (item.value === undefined || !Number.isFinite(item.value)) continue;
    const entry: SvdEnumeratedValue = {
      name: item.name,
      value: item.value >>> 0,
    };
    if (item.description) {
      entry.description = item.description;
    }
    out.push(entry);
  }
  return out;
}

function mergeEnumGroups(
  groups: RawEnumeratedValues[],
  localEnums: Map<string, SvdEnumeratedValue[]>,
  globalEnums: Map<string, SvdEnumeratedValue[]>
): SvdEnumeratedValue[] | undefined {
  if (groups.length === 0) return undefined;

  // 优先选择 read-write / 未指定 usage / read，随后再补充 write 枚举项
  const prioritized = [...groups].sort((a, b) => enumUsagePriority(a.usage) - enumUsagePriority(b.usage));
  const merged: SvdEnumeratedValue[] = [];
  const seenValues = new Set<number>();

  for (const g of prioritized) {
    let entries: SvdEnumeratedValue[] | undefined;
    if (g.values.length > 0) {
      entries = buildEnumList(g);
    } else if (g.derivedFrom) {
      entries = lookupDerivedEnum(g.derivedFrom, localEnums, globalEnums);
    }
    if (!entries || entries.length === 0) continue;

    for (const e of entries) {
      if (seenValues.has(e.value)) continue;
      seenValues.add(e.value);
      merged.push(e);
    }
  }

  return merged.length > 0 ? merged : undefined;
}

function enumUsagePriority(usage?: string): number {
  const u = usage?.toLowerCase();
  if (!u || u === 'read-write') return 0;
  if (u === 'read') return 1;
  return 2;
}

function lookupDerivedEnum(
  ref: string,
  localEnums: Map<string, SvdEnumeratedValue[]>,
  globalEnums: Map<string, SvdEnumeratedValue[]>
): SvdEnumeratedValue[] | undefined {
  const direct = localEnums.get(ref) ?? globalEnums.get(ref);
  if (direct) return direct;
  const lastDot = ref.lastIndexOf('.');
  if (lastDot >= 0) {
    const tail = ref.slice(lastDot + 1);
    return localEnums.get(tail) ?? globalEnums.get(tail);
  }
  return undefined;
}

function collectPeripheralEnums(
  periph: RawPeripheral,
  localEnums: Map<string, SvdEnumeratedValue[]>,
  globalEnums: Map<string, SvdEnumeratedValue[]>
): void {
  const visitRegister = (reg: RawRegister) => {
    for (const field of reg.fields) {
      for (const eg of field.enumGroups) {
        if (eg.values.length === 0) continue;
        const list = buildEnumList(eg);
        if (list.length === 0) continue;
        if (eg.name) {
          localEnums.set(eg.name, list);
          if (!globalEnums.has(eg.name)) globalEnums.set(eg.name, list);
          const qualified = `${reg.name}.${field.name}.${eg.name}`;
          localEnums.set(qualified, list);
          globalEnums.set(`${periph.name}.${qualified}`, list);
        }
      }
    }
  };

  const visitCluster = (cluster: RawCluster) => {
    for (const reg of cluster.registers) visitRegister(reg);
    for (const sub of cluster.clusters) visitCluster(sub);
  };

  for (const reg of periph.registers) visitRegister(reg);
  for (const cluster of periph.clusters) visitCluster(cluster);
}

function expandField(
  raw: RawField,
  localEnums: Map<string, SvdEnumeratedValue[]>,
  globalEnums: Map<string, SvdEnumeratedValue[]>,
  regFieldsByName: Map<string, RawField>
): SvdField[] {
  let effective = raw;
  if (raw.derivedFrom) {
    const base = regFieldsByName.get(raw.derivedFrom);
    if (base) {
      effective = {
        ...base,
        ...raw,
        description: raw.description || base.description,
        access: raw.access ?? base.access,
        enumGroups: raw.enumGroups.length > 0 ? raw.enumGroups : base.enumGroups,
      };
    }
  }

  const pos = resolveBitPosition(effective);
  const enumeratedValues = mergeEnumGroups(effective.enumGroups, localEnums, globalEnums);

  if (effective.dim && effective.dim > 0) {
    const indices = expandDimIndex(effective.dim, effective.dimIndex);
    const inc = effective.dimIncrement ?? pos.bitWidth;
    const expanded: SvdField[] = [];
    for (let i = 0; i < indices.length; i++) {
      const f: SvdField = {
        name: substituteDimName(effective.name, indices[i]),
        description: effective.description,
        bitOffset: pos.bitOffset + i * inc,
        bitWidth: pos.bitWidth,
      };
      if (effective.access) f.access = effective.access;
      if (enumeratedValues) f.enumeratedValues = enumeratedValues;
      expanded.push(f);
    }
    return expanded;
  }

  const single: SvdField = {
    name: effective.name,
    description: effective.description,
    bitOffset: pos.bitOffset,
    bitWidth: pos.bitWidth,
  };
  if (effective.access) single.access = effective.access;
  if (enumeratedValues) single.enumeratedValues = enumeratedValues;
  return [single];
}

function expandRegister(
  raw: RawRegister,
  baseAddress: number,
  offsetPrefix: number,
  namePrefix: string,
  prependToName: string,
  appendToName: string,
  defaults: InheritedDefaults,
  localEnums: Map<string, SvdEnumeratedValue[]>,
  globalEnums: Map<string, SvdEnumeratedValue[]>,
  regLookup: Map<string, RawRegister>
): SvdRegister[] {
  let effective = raw;
  if (raw.derivedFrom) {
    const base = regLookup.get(raw.derivedFrom);
    if (base) {
      effective = {
        ...base,
        ...raw,
        description: raw.description || base.description,
        size: raw.size ?? base.size,
        access: raw.access ?? base.access,
        resetValue: raw.resetValue ?? base.resetValue,
        fields: raw.fields.length > 0 ? raw.fields : base.fields,
      };
    }
  }

  const regFieldsByName = new Map<string, RawField>();
  for (const f of effective.fields) {
    if (f.name) regFieldsByName.set(f.name, f);
  }

  const fields: SvdField[] = [];
  for (const f of effective.fields) {
    fields.push(...expandField(f, localEnums, globalEnums, regFieldsByName));
  }
  fields.sort((a, b) => b.bitOffset - a.bitOffset);

  const size = effective.size ?? defaults.size;
  const access = effective.access ?? defaults.access;
  const resetValue = (effective.resetValue ?? defaults.resetValue) >>> 0;

  if (effective.dim && effective.dim > 0) {
    const indices = expandDimIndex(effective.dim, effective.dimIndex);
    const inc = effective.dimIncrement ?? Math.max(1, Math.ceil(size / 8));
    const out: SvdRegister[] = [];
    for (let i = 0; i < indices.length; i++) {
      const token = indices[i];
      const baseName = substituteDimName(effective.name, token);
      const fullName = `${prependToName}${namePrefix ? `${namePrefix}_${baseName}` : baseName}${appendToName}`;
      const addressOffset = offsetPrefix + effective.addressOffset + i * inc;
      const reg: SvdRegister = {
        name: fullName,
        description: effective.description,
        addressOffset,
        address: baseAddress + addressOffset,
        size,
        access,
        resetValue,
        fields,
      };
      if (effective.displayName && effective.displayName.includes('%s')) {
        reg.displayName = substituteDimName(effective.displayName, token);
      }
      out.push(reg);
    }
    return out;
  }

  const fullName = `${prependToName}${namePrefix ? `${namePrefix}_${effective.name}` : effective.name}${appendToName}`;
  const addressOffset = offsetPrefix + effective.addressOffset;
  const reg: SvdRegister = {
    name: fullName,
    description: effective.description,
    addressOffset,
    address: baseAddress + addressOffset,
    size,
    access,
    resetValue,
    fields,
  };
  // 仅当不属于 cluster 数组展开，或 displayName 本身与最终名有差异时保留 displayName
  if (effective.displayName && !namePrefix) {
    reg.displayName = effective.displayName;
  }
  return [reg];
}

function expandCluster(
  raw: RawCluster,
  baseAddress: number,
  offsetPrefix: number,
  namePrefix: string,
  prependToName: string,
  appendToName: string,
  parentDefaults: InheritedDefaults,
  localEnums: Map<string, SvdEnumeratedValue[]>,
  globalEnums: Map<string, SvdEnumeratedValue[]>,
  clusterLookup: Map<string, RawCluster>
): SvdRegister[] {
  let effective = raw;
  if (raw.derivedFrom) {
    const base = clusterLookup.get(raw.derivedFrom);
    if (base) {
      effective = {
        ...base,
        ...raw,
        description: raw.description || base.description,
        registers: raw.registers.length > 0 ? raw.registers : base.registers,
        clusters: raw.clusters.length > 0 ? raw.clusters : base.clusters,
      };
    }
  }

  const defaults: InheritedDefaults = {
    size: effective.size ?? parentDefaults.size,
    access: effective.access ?? parentDefaults.access,
    resetValue: effective.resetValue ?? parentDefaults.resetValue,
  };

  const regLookup = new Map<string, RawRegister>();
  for (const r of effective.registers) {
    if (r.name) regLookup.set(r.name, r);
  }
  const subClusterLookup = new Map<string, RawCluster>();
  for (const c of effective.clusters) {
    if (c.name) subClusterLookup.set(c.name, c);
  }

  const out: SvdRegister[] = [];
  if (effective.dim && effective.dim > 0) {
    const indices = expandDimIndex(effective.dim, effective.dimIndex);
    const inc = effective.dimIncrement ?? 0;
    for (let i = 0; i < indices.length; i++) {
      const instName = substituteDimName(effective.name, indices[i]);
      const nextPrefix = namePrefix ? `${namePrefix}_${instName}` : instName;
      const nextOffset = offsetPrefix + effective.addressOffset + i * inc;
      for (const r of effective.registers) {
        out.push(
          ...expandRegister(
            r,
            baseAddress,
            nextOffset,
            nextPrefix,
            prependToName,
            appendToName,
            defaults,
            localEnums,
            globalEnums,
            regLookup
          )
        );
      }
      for (const sub of effective.clusters) {
        out.push(
          ...expandCluster(
            sub,
            baseAddress,
            nextOffset,
            nextPrefix,
            prependToName,
            appendToName,
            defaults,
            localEnums,
            globalEnums,
            subClusterLookup
          )
        );
      }
    }
    return out;
  }

  const nextPrefix = namePrefix ? `${namePrefix}_${effective.name}` : effective.name;
  const nextOffset = offsetPrefix + effective.addressOffset;
  for (const r of effective.registers) {
    out.push(
      ...expandRegister(
        r,
        baseAddress,
        nextOffset,
        nextPrefix,
        prependToName,
        appendToName,
        defaults,
        localEnums,
        globalEnums,
        regLookup
      )
    );
  }
  for (const sub of effective.clusters) {
    out.push(
      ...expandCluster(
        sub,
        baseAddress,
        nextOffset,
        nextPrefix,
        prependToName,
        appendToName,
        defaults,
        localEnums,
        globalEnums,
        subClusterLookup
      )
    );
  }
  return out;
}

// ==================== 主解析入口 ====================

/**
 * 解析 CMSIS-SVD 1.1 XML 文本为结构化 `SvdDevice` 模型。
 */
export function parseSvd(xml: string): SvdDevice {
  let deviceName = '';
  let deviceDescription = '';
  let cpuName: string | undefined;
  let deviceSize = 32;
  let deviceAccess = 'read-write';
  let deviceResetValue = 0;

  const rawPeripherals: RawPeripheral[] = [];

  const stack: StackFrame[] = [{ kind: 'root', tag: '', text: '' }];
  let ignoredDepth = 0;

  const len = xml.length;
  let pos = len > 0 && xml.charCodeAt(0) === 0xfeff ? 1 : 0;

  while (pos < len) {
    const lt = xml.indexOf('<', pos);
    if (lt < 0) break;

    // 仅在活跃叶子节点收集文本，跳过大量格式化缩进空白
    if (lt > pos && ignoredDepth === 0) {
      const top = stack[stack.length - 1];
      if (top.kind === 'leaf') {
        top.text += xml.slice(pos, lt);
      }
    }

    if (lt + 1 >= len) break;
    const nextChar = xml.charCodeAt(lt + 1);

    // 1. 注释 / CDATA / DOCTYPE: <!
    if (nextChar === 33 /* '!' */) {
      if (xml.startsWith('<!--', lt)) {
        const end = xml.indexOf('-->', lt + 4);
        pos = end >= 0 ? end + 3 : len;
        continue;
      }
      if (xml.startsWith('<![CDATA[', lt)) {
        const end = xml.indexOf(']]>', lt + 9);
        if (end >= 0) {
          if (ignoredDepth === 0) {
            const top = stack[stack.length - 1];
            if (top.kind === 'leaf') {
              top.text += xml.slice(lt + 9, end);
            }
          }
          pos = end + 3;
        } else {
          pos = len;
        }
        continue;
      }
      const end = xml.indexOf('>', lt + 2);
      pos = end >= 0 ? end + 1 : len;
      continue;
    }

    // 2. XML 处理指令: <?...?>
    if (nextChar === 63 /* '?' */) {
      const end = xml.indexOf('?>', lt + 2);
      pos = end >= 0 ? end + 2 : len;
      continue;
    }

    const gt = xml.indexOf('>', lt + 1);
    if (gt < 0) break;

    // 3. 闭合标签: </tag>
    if (nextChar === 47 /* '/' */) {
      if (ignoredDepth > 0) {
        ignoredDepth--;
        pos = gt + 1;
        continue;
      }

      if (stack.length > 1) {
        const closed = stack.pop()!;
        const parent = stack[stack.length - 1];
        if (closed.kind === 'leaf') {
          applyLeafValue(parent, closed.tag, closed.text);
        } else if (closed.kind === 'device') {
          // device 闭合无需额外操作
        }
      }
      pos = gt + 1;
      continue;
    }

    // 4. 开始标签或自闭合标签: <tag ...> 或 <tag .../>
    const selfClosing = xml.charCodeAt(gt - 1) === 47 /* '/' */;
    const contentEnd = selfClosing ? gt - 1 : gt;

    let nameEnd = lt + 1;
    while (nameEnd < contentEnd && !isXmlWhitespace(xml.charCodeAt(nameEnd))) {
      nameEnd++;
    }
    const tag = xml.slice(lt + 1, nameEnd);
    pos = gt + 1;

    if (ignoredDepth > 0) {
      if (!selfClosing) ignoredDepth++;
      continue;
    }

    if (IGNORED_CONTAINERS.has(tag)) {
      if (!selfClosing) ignoredDepth = 1;
      continue;
    }

    const parent = stack[stack.length - 1];

    // 处理自闭合标签（特别是 <enumeratedValues derivedFrom="..."/>）
    if (selfClosing) {
      if (tag === 'enumeratedValues' && parent.kind === 'field' && parent.field) {
        const derivedFrom = extractDerivedFromAttr(xml, nameEnd, contentEnd);
        if (derivedFrom) {
          parent.field.enumGroups.push({ derivedFrom, values: [] });
        }
      }
      continue;
    }

    // 根据父节点与当前标签入栈对应语义帧
    if (tag === 'device' && parent.kind === 'root') {
      stack.push({ kind: 'device', tag, text: '' });
      continue;
    }

    if (tag === 'cpu' && parent.kind === 'device') {
      stack.push({ kind: 'cpu', tag, text: '' });
      continue;
    }

    if (tag === 'peripherals' && parent.kind === 'device') {
      stack.push({ kind: 'peripherals', tag, text: '' });
      continue;
    }

    if (tag === 'peripheral' && parent.kind === 'peripherals') {
      const derivedFrom = extractDerivedFromAttr(xml, nameEnd, contentEnd);
      const periph: RawPeripheral = {
        name: '',
        baseAddress: 0,
        derivedFrom,
        registers: [],
        clusters: [],
      };
      rawPeripherals.push(periph);
      stack.push({ kind: 'peripheral', tag, text: '', peripheral: periph });
      continue;
    }

    if (tag === 'registers' && parent.kind === 'peripheral' && parent.peripheral) {
      stack.push({ kind: 'registers', tag, text: '', peripheral: parent.peripheral });
      continue;
    }

    if (tag === 'cluster' && (parent.kind === 'registers' || parent.kind === 'cluster')) {
      const derivedFrom = extractDerivedFromAttr(xml, nameEnd, contentEnd);
      const cluster: RawCluster = {
        name: '',
        description: '',
        derivedFrom,
        addressOffset: 0,
        registers: [],
        clusters: [],
      };
      if (parent.kind === 'registers' && parent.peripheral) {
        parent.peripheral.clusters.push(cluster);
      } else if (parent.kind === 'cluster' && parent.cluster) {
        parent.cluster.clusters.push(cluster);
      }
      stack.push({ kind: 'cluster', tag, text: '', cluster });
      continue;
    }

    if (tag === 'register' && (parent.kind === 'registers' || parent.kind === 'cluster')) {
      const derivedFrom = extractDerivedFromAttr(xml, nameEnd, contentEnd);
      const register: RawRegister = {
        name: '',
        description: '',
        derivedFrom,
        addressOffset: 0,
        fields: [],
      };
      if (parent.kind === 'registers' && parent.peripheral) {
        parent.peripheral.registers.push(register);
      } else if (parent.kind === 'cluster' && parent.cluster) {
        parent.cluster.registers.push(register);
      }
      stack.push({ kind: 'register', tag, text: '', register });
      continue;
    }

    if (tag === 'fields' && parent.kind === 'register' && parent.register) {
      stack.push({ kind: 'fields', tag, text: '', register: parent.register });
      continue;
    }

    if (tag === 'field' && parent.kind === 'fields' && parent.register) {
      const derivedFrom = extractDerivedFromAttr(xml, nameEnd, contentEnd);
      const field: RawField = {
        name: '',
        description: '',
        derivedFrom,
        enumGroups: [],
      };
      parent.register.fields.push(field);
      stack.push({ kind: 'field', tag, text: '', field });
      continue;
    }

    if (tag === 'enumeratedValues' && parent.kind === 'field' && parent.field) {
      const derivedFrom = extractDerivedFromAttr(xml, nameEnd, contentEnd);
      const enumGroup: RawEnumeratedValues = {
        derivedFrom,
        values: [],
      };
      parent.field.enumGroups.push(enumGroup);
      stack.push({ kind: 'enumeratedValues', tag, text: '', enumGroup });
      continue;
    }

    if (tag === 'enumeratedValue' && parent.kind === 'enumeratedValues' && parent.enumGroup) {
      const enumVal: RawEnumeratedValue = { name: '' };
      parent.enumGroup.values.push(enumVal);
      stack.push({ kind: 'enumeratedValue', tag, text: '', enumVal });
      continue;
    }

    if (LEAF_TAGS.has(tag)) {
      stack.push({ kind: 'leaf', tag, text: '' });
      continue;
    }

    // 其余未识别的子标签作为忽略子树跳过
    ignoredDepth = 1;
  }

  function applyLeafValue(parent: StackFrame, tag: string, rawText: string): void {
    switch (parent.kind) {
      case 'device': {
        if (tag === 'name') deviceName = decodeXmlEntities(rawText.trim());
        else if (tag === 'description') deviceDescription = normalizeDescription(rawText);
        else if (tag === 'size') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v) && v > 0) deviceSize = v;
        } else if (tag === 'access') {
          const a = rawText.trim();
          if (a) deviceAccess = a;
        } else if (tag === 'resetValue') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) deviceResetValue = v >>> 0;
        }
        break;
      }
      case 'cpu': {
        if (tag === 'name') cpuName = decodeXmlEntities(rawText.trim());
        break;
      }
      case 'peripheral': {
        const p = parent.peripheral;
        if (!p) break;
        if (tag === 'name') p.name = decodeXmlEntities(rawText.trim());
        else if (tag === 'groupName') p.groupName = decodeXmlEntities(rawText.trim());
        else if (tag === 'description') p.description = normalizeDescription(rawText);
        else if (tag === 'baseAddress') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) p.baseAddress = v;
        } else if (tag === 'size') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v) && v > 0) p.size = v;
        } else if (tag === 'access') {
          const a = rawText.trim();
          if (a) p.access = a;
        } else if (tag === 'resetValue') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) p.resetValue = v >>> 0;
        } else if (tag === 'prependToName') {
          p.prependToName = decodeXmlEntities(rawText.trim());
        } else if (tag === 'appendToName') {
          p.appendToName = decodeXmlEntities(rawText.trim());
        }
        break;
      }
      case 'cluster': {
        const c = parent.cluster;
        if (!c) break;
        if (tag === 'name') c.name = decodeXmlEntities(rawText.trim());
        else if (tag === 'description') c.description = normalizeDescription(rawText);
        else if (tag === 'addressOffset') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) c.addressOffset = v;
        } else if (tag === 'size') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v) && v > 0) c.size = v;
        } else if (tag === 'access') {
          const a = rawText.trim();
          if (a) c.access = a;
        } else if (tag === 'resetValue') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) c.resetValue = v >>> 0;
        } else if (tag === 'dim') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v) && v > 0) c.dim = v;
        } else if (tag === 'dimIncrement') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) c.dimIncrement = v;
        } else if (tag === 'dimIndex') {
          c.dimIndex = rawText.trim();
        }
        break;
      }
      case 'register': {
        const r = parent.register;
        if (!r) break;
        if (tag === 'name') r.name = decodeXmlEntities(rawText.trim());
        else if (tag === 'displayName') r.displayName = decodeXmlEntities(rawText.trim());
        else if (tag === 'description') r.description = normalizeDescription(rawText);
        else if (tag === 'addressOffset') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) r.addressOffset = v;
        } else if (tag === 'size') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v) && v > 0) r.size = v;
        } else if (tag === 'access') {
          const a = rawText.trim();
          if (a) r.access = a;
        } else if (tag === 'resetValue') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) r.resetValue = v >>> 0;
        } else if (tag === 'dim') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v) && v > 0) r.dim = v;
        } else if (tag === 'dimIncrement') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) r.dimIncrement = v;
        } else if (tag === 'dimIndex') {
          r.dimIndex = rawText.trim();
        }
        break;
      }
      case 'field': {
        const f = parent.field;
        if (!f) break;
        if (tag === 'name') f.name = decodeXmlEntities(rawText.trim());
        else if (tag === 'description') f.description = normalizeDescription(rawText);
        else if (tag === 'bitOffset') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) f.bitOffset = v;
        } else if (tag === 'bitWidth') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) f.bitWidth = v;
        } else if (tag === 'lsb') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) f.lsb = v;
        } else if (tag === 'msb') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) f.msb = v;
        } else if (tag === 'bitRange') {
          f.bitRange = rawText.trim();
        } else if (tag === 'access') {
          const a = rawText.trim();
          if (a) f.access = a;
        } else if (tag === 'dim') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v) && v > 0) f.dim = v;
        } else if (tag === 'dimIncrement') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) f.dimIncrement = v;
        } else if (tag === 'dimIndex') {
          f.dimIndex = rawText.trim();
        }
        break;
      }
      case 'enumeratedValues': {
        const eg = parent.enumGroup;
        if (!eg) break;
        if (tag === 'name') eg.name = decodeXmlEntities(rawText.trim());
        else if (tag === 'usage') eg.usage = rawText.trim();
        break;
      }
      case 'enumeratedValue': {
        const ev = parent.enumVal;
        if (!ev) break;
        if (tag === 'name') ev.name = decodeXmlEntities(rawText.trim());
        else if (tag === 'description') ev.description = normalizeDescription(rawText);
        else if (tag === 'value') {
          const v = parseSvdNumber(rawText);
          if (Number.isFinite(v)) ev.value = v;
        } else if (tag === 'isDefault') {
          ev.isDefault = rawText.trim().toLowerCase() === 'true' || rawText.trim() === '1';
        }
        break;
      }
      default:
        break;
    }
  }

  // 第一阶段：全局枚举索引 + 展开每个外设自身定义的寄存器与簇
  const globalEnums = new Map<string, SvdEnumeratedValue[]>();
  const periphLocalEnums = new Map<RawPeripheral, Map<string, SvdEnumeratedValue[]>>();
  for (const rp of rawPeripherals) {
    const localEnums = new Map<string, SvdEnumeratedValue[]>();
    collectPeripheralEnums(rp, localEnums, globalEnums);
    periphLocalEnums.set(rp, localEnums);
  }

  const rawByName = new Map<string, RawPeripheral>();
  for (const rp of rawPeripherals) {
    if (rp.name) rawByName.set(rp.name, rp);
  }

  const deviceDefaults: InheritedDefaults = {
    size: deviceSize,
    access: deviceAccess,
    resetValue: deviceResetValue,
  };

  // 第二阶段：解析外设并递归展开 derivedFrom 继承链（支持任意声明顺序与链式继承）
  const resolvedByName = new Map<string, SvdPeripheral>();
  const visiting = new Set<string>();

  function resolvePeripheral(rp: RawPeripheral): SvdPeripheral {
    if (rp.name && resolvedByName.has(rp.name)) {
      return resolvedByName.get(rp.name)!;
    }

    let base: SvdPeripheral | undefined;
    if (rp.derivedFrom && !visiting.has(rp.derivedFrom)) {
      const baseRaw = rawByName.get(rp.derivedFrom);
      if (baseRaw) {
        if (rp.name) visiting.add(rp.name);
        base = resolvePeripheral(baseRaw);
        if (rp.name) visiting.delete(rp.name);
      }
    }

    const defaults: InheritedDefaults = {
      size: rp.size ?? deviceDefaults.size,
      access: rp.access ?? deviceDefaults.access,
      resetValue: rp.resetValue ?? deviceDefaults.resetValue,
    };

    const localEnums = periphLocalEnums.get(rp) ?? new Map<string, SvdEnumeratedValue[]>();
    const regLookup = new Map<string, RawRegister>();
    for (const r of rp.registers) {
      if (r.name) regLookup.set(r.name, r);
    }
    const clusterLookup = new Map<string, RawCluster>();
    for (const c of rp.clusters) {
      if (c.name) clusterLookup.set(c.name, c);
    }

    const prepend = rp.prependToName ?? '';
    const append = rp.appendToName ?? '';

    const ownRegisters: SvdRegister[] = [];
    for (const r of rp.registers) {
      ownRegisters.push(
        ...expandRegister(
          r,
          rp.baseAddress,
          0,
          '',
          prepend,
          append,
          defaults,
          localEnums,
          globalEnums,
          regLookup
        )
      );
    }
    for (const c of rp.clusters) {
      ownRegisters.push(
        ...expandCluster(
          c,
          rp.baseAddress,
          0,
          '',
          prepend,
          append,
          defaults,
          localEnums,
          globalEnums,
          clusterLookup
        )
      );
    }

    let finalRegisters: SvdRegister[];
    if (base) {
      // 复制基外设寄存器列表并按当前外设的新 baseAddress 重算绝对地址
      finalRegisters = base.registers.map((reg) => ({
        ...reg,
        address: rp.baseAddress + reg.addressOffset,
      }));
      if (ownRegisters.length > 0) {
        const indexByName = new Map<string, number>();
        for (let i = 0; i < finalRegisters.length; i++) {
          indexByName.set(finalRegisters[i].name, i);
        }
        for (const own of ownRegisters) {
          const existingIdx = indexByName.get(own.name);
          if (existingIdx !== undefined) {
            finalRegisters[existingIdx] = own;
          } else {
            indexByName.set(own.name, finalRegisters.length);
            finalRegisters.push(own);
          }
        }
      }
    } else {
      finalRegisters = ownRegisters;
    }

    finalRegisters.sort((a, b) => a.addressOffset - b.addressOffset);

    const peripheral: SvdPeripheral = {
      name: rp.name,
      groupName: rp.groupName ?? base?.groupName ?? rp.name,
      description: rp.description ?? base?.description ?? '',
      baseAddress: rp.baseAddress,
      registers: finalRegisters,
    };

    if (rp.name) {
      resolvedByName.set(rp.name, peripheral);
    }
    return peripheral;
  }

  const peripherals: SvdPeripheral[] = [];
  for (const rp of rawPeripherals) {
    peripherals.push(resolvePeripheral(rp));
  }

  const device: SvdDevice = {
    name: deviceName,
    description: deviceDescription,
    peripherals,
  };
  if (cpuName) {
    device.cpuName = cpuName;
  }
  return device;
}

// ==================== 位域运算与格式化辅助函数 ====================

/**
 * 从寄存器原始整数值中提取指定位域的无符号值。
 */
export function extractFieldValue(
  regVal: number,
  field: Pick<SvdField, 'bitOffset' | 'bitWidth'>
): number {
  const width = Math.max(0, Math.min(32, field.bitWidth));
  if (width === 0) return 0;
  const mask = width >= 32 ? 0xffffffff : ((1 << width) - 1) >>> 0;
  return ((regVal >>> field.bitOffset) & mask) >>> 0;
}

/**
 * 将新位域值按位写回寄存器原值（只修改目标位域，其余位保持不变），返回无符号 32 位结果。
 */
export function applyFieldValue(
  regVal: number,
  field: Pick<SvdField, 'bitOffset' | 'bitWidth'>,
  newVal: number
): number {
  const width = Math.max(0, Math.min(32, field.bitWidth));
  if (width === 0) return regVal >>> 0;
  const mask = width >= 32 ? 0xffffffff : ((1 << width) - 1) >>> 0;
  const shiftedMask = (mask << field.bitOffset) >>> 0;
  const cleared = ((regVal >>> 0) & ~shiftedMask) >>> 0;
  const inserted = (((newVal >>> 0) & mask) << field.bitOffset) >>> 0;
  return (cleared | inserted) >>> 0;
}

/**
 * 查找位域当前数值对应的枚举定义。
 */
export function findEnumeratedValue(
  val: number,
  field: Pick<SvdField, 'enumeratedValues'>
): SvdEnumeratedValue | undefined {
  if (!field.enumeratedValues || field.enumeratedValues.length === 0) return undefined;
  const u = val >>> 0;
  return field.enumeratedValues.find((e) => (e.value >>> 0) === u);
}

/**
 * 格式化位域范围标签，例如 `[5:3]` 或 `[6:6]`。
 */
export function formatBitRange(field: Pick<SvdField, 'bitOffset' | 'bitWidth'>): string {
  const lsb = field.bitOffset;
  const msb = field.bitOffset + Math.max(1, field.bitWidth) - 1;
  return `[${msb}:${lsb}]`;
}

/**
 * 按指定进制格式化寄存器数值。
 */
export function formatRegisterValue(
  val: number,
  sizeBits = 32,
  format: SvdValueFormat = 'hex'
): string {
  const bits = Math.max(1, Math.min(32, sizeBits));
  const mask = bits >= 32 ? 0xffffffff : ((1 << bits) - 1) >>> 0;
  const u = ((val >>> 0) & mask) >>> 0;

  switch (format) {
    case 'hex': {
      const digits = Math.max(1, Math.ceil(bits / 4));
      return `0x${u.toString(16).toUpperCase().padStart(digits, '0')}`;
    }
    case 'bin': {
      return `0b${u.toString(2).padStart(bits, '0')}`;
    }
    case 'dec': {
      return u.toString(10);
    }
  }
}

/**
 * 按指定进制格式化位域数值，并在匹配 `<enumeratedValues>` 时附带枚举名称。
 */
export function formatFieldValue(
  val: number,
  field: Pick<SvdField, 'bitWidth' | 'enumeratedValues'>,
  format: SvdValueFormat = 'hex'
): string {
  const bits = Math.max(1, Math.min(32, field.bitWidth));
  const mask = bits >= 32 ? 0xffffffff : ((1 << bits) - 1) >>> 0;
  const u = ((val >>> 0) & mask) >>> 0;

  let base: string;
  switch (format) {
    case 'hex': {
      if (bits === 1) {
        base = u.toString(10);
      } else {
        const digits = Math.max(1, Math.ceil(bits / 4));
        base = `0x${u.toString(16).toUpperCase().padStart(digits, '0')}`;
      }
      break;
    }
    case 'bin': {
      base = `0b${u.toString(2).padStart(bits, '0')}`;
      break;
    }
    case 'dec': {
      base = u.toString(10);
      break;
    }
  }

  const matched = findEnumeratedValue(u, field);
  return matched ? `${base} (${matched.name})` : base;
}
