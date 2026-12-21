// SPDX-License-Identifier: Apache-2.0
/**
 * Mambo Web IDE 设备树（zephyr.dts）外设、引脚占用与 DMA 冲突分析引擎
 *
 * 零外部依赖，纯 TypeScript 递归下降 DTS 解析器：
 * 1. 兼容 Zephyr 展平后的 `build/zephyr/zephyr.dts` 及未展平板级 `.dts`/`.overlay`
 * 2. 提取全部 `status = "okay"` 外设及总线子节点摘要（SPI/CAN/UART/I2C/TIM/PWM/ADC/USB/GPIO）
 * 3. 从 `pinctrl-*` 与 `*-gpios` 精准反推物理引脚号（如 PA5/PC4/PD0），保留精确源码行号
 * 4. 提取 STM32 `dma1`/`dma2`/`dmamux1` 通道与流分配表
 * 5. 自动检测物理引脚冲突 (`pin-conflict`) 与 DMA Stream/通道冲突 (`dma-conflict`) 并输出健康评分
 */

import { BOARD_SPECS, type SupportedBoardId } from './types.ts';
import {
  buildGpioToPackagePosMap,
  inferMcuFromDtsText,
  resolveMcuPackage,
  type McuPackageSpec,
  type Stm32PackageIndex,
} from './stm32-packages.ts';

// ==================== 公共类型定义 ====================

export type PeripheralCategory =
  | 'SPI'
  | 'CAN'
  | 'UART'
  | 'I2C'
  | 'TIM/PWM'
  | 'ADC'
  | 'USB'
  | 'GPIO/Sensor'
  | 'Other';

export interface DtsProperty {
  name: string;
  line: number;
  rawValue: string;
  isBoolean: boolean;
  strings: string[];
  /** 每个 `< ... >` 单元格分组内的 token 数组（括号表达式已自动合并为单元素） */
  cellGroups: string[][];
  /** 属性值中出现的所有 phandle 引用名（已去 `&` 前缀） */
  phandles: string[];
}

export interface DtsNode {
  name: string;
  unitAddress?: string;
  fullPath: string;
  labels: string[];
  /** 若为 `&ref { ... };` 形式的覆写块，记录引用目标标签 */
  refTarget?: string;
  line: number;
  endLine: number;
  properties: Map<string, DtsProperty>;
  deletedProperties?: Set<string>;
  children: DtsNode[];
}

export interface ParsedDeviceTree {
  root: DtsNode;
  labelToNode: Map<string, DtsNode>;
  warnings: string[];
}

export interface PinAssignment {
  /** 归一化物理引脚名，如 PA5、PC4、PD0 */
  pin: string;
  port: string;
  pinNumber: number;
  /** 所属外设显示名（如 SPI1、USART1、bmi08x_accel） */
  peripheral: string;
  /** 顶层父总线外设（若有，如 SPI1） */
  parentPeripheral?: string;
  peripheralPath: string;
  category: PeripheralCategory;
  /** 信号角色，如 SCK / MISO / TX / RX / CS / INT (EXTI4) / GPIO */
  signal: string;
  /** 来源类型 */
  source: 'pinctrl' | 'gpio';
  /** pinctrl 节点名或属性名 */
  sourceRef: string;
  /** 在 zephyr.dts 中的精确行号（1-based，供点击跳转） */
  line: number;
  /** 若来自 pinctrl 定义节点，附带定义行号 */
  pinctrlDefLine?: number;
  /** 所属外设的有效状态（显式 status="okay" 或未禁用隐式 okay） */
  status?: 'okay' | 'implicit-okay';
  /** 芯片物理封装焊球位/脚号（如 UFBGA176 的 M14，LQFP100 的 53） */
  packagePosition?: string;
}

export interface DmaAssignment {
  controller: string;
  stream: number;
  channel: number;
  /** 冲突检测唯一键，例如 dma2:stream7 或 dmamux1:stream2 */
  resourceKey: string;
  directionName?: string;
  flags?: string;
  peripheral: string;
  peripheralPath: string;
  category: PeripheralCategory;
  line: number;
}

export interface PeripheralChildSummary {
  name: string;
  label?: string;
  compatible?: string;
  reg?: string;
  maxFrequencyHz?: number;
  intPins: string[];
  gpioPins: string[];
  line: number;
}

export interface PeripheralInfo {
  name: string;
  displayName: string;
  label?: string;
  path: string;
  category: PeripheralCategory;
  compatible: string[];
  status: 'okay' | 'disabled' | 'implicit-okay';
  line: number;
  /** 速率/频率（Hz 或 bps），取自 clock-frequency / bitrate / current-speed / spi-max-frequency */
  frequencyHz?: number;
  /** 中断号列表 */
  interrupts: number[];
  pins: PinAssignment[];
  dmas: DmaAssignment[];
  children: PeripheralChildSummary[];
  /** 一行式人类可读摘要，例如 `SPI1 -> bmi08x_accel / bmi08x_gyro (8 MHz, No DMA, PC4 EXTI4 / PC5 EXTI5)` */
  summary: string;
}

export type PinoutConflictKind = 'pin-conflict' | 'dma-conflict';

export interface PinoutConflict {
  kind: PinoutConflictKind;
  severity: 'error' | 'warning';
  /** 冲突资源名，例如 PA5 或 DMA1 Stream3 */
  resource: string;
  participants: Array<{
    peripheral: string;
    path: string;
    signal: string;
    line: number;
    status?: 'okay' | 'implicit-okay';
  }>;
  message: string;
  suggestion: string;
}

export interface BoardPinoutSummary {
  board: string;
  mcu: string;
  packageType?: string;
  packageKind?: 'BGA' | 'LQFP';
  totalPackagePins?: number;
  gpioPackagePins?: number;
  typicalInterfaces: string[];
  enabledPeripheralCount: number;
  disabledPeripheralCount?: number;
  categoryCounts: Record<PeripheralCategory, number>;
  usedPinCount: number;
  usedDmaCount: number;
  pinConflictCount: number;
  dmaConflictCount: number;
}

export interface PinoutAnalysisReport {
  board: string;
  packageSpec?: McuPackageSpec;
  peripherals: PeripheralInfo[];
  pins: PinAssignment[];
  dmas: DmaAssignment[];
  conflicts: PinoutConflict[];
  boardSummary: BoardPinoutSummary;
  healthScore: number;
  healthGrade: 'excellent' | 'good' | 'warning' | 'critical';
  warnings: string[];
}

export interface AnalyzePinoutOptions {
  /** 可选：来自同源 assets/toolchain/stm32-packages.json.gz 的全系列 ST 官方封装索引 */
  packageIndex?: Stm32PackageIndex | null;
  /** 可选：显式指定目标 MCU 型号（用于非内置开发板） */
  mcuHint?: string;
}

// ==================== 词法器 (Tokenizer) ====================

type TokenKind =
  | 'ident'
  | 'string'
  | 'symbol'
  | 'eof';

interface DtsToken {
  kind: TokenKind;
  value: string;
  line: number;
  column: number;
}

const PREPROC_DIRECTIVE_RE = /^(?:include|define|undef|ifdef|ifndef|if|elif|else|endif|pragma|line|error|warning)\b|^\d+\s+"/;

function tokenizeDts(text: string): DtsToken[] {
  const tokens: DtsToken[] = [];
  const len = text.length;
  let i = 0;
  let line = 1;
  let col = 1;
  let atLineStart = true;

  const advance = (): string => {
    const ch = text[i++];
    if (ch === '\n') {
      line++;
      col = 1;
      atLineStart = true;
    } else {
      col++;
      if (ch !== ' ' && ch !== '\t' && ch !== '\r') {
        atLineStart = false;
      }
    }
    return ch;
  };

  while (i < len) {
    const ch = text[i];

    // 空白符
    if (ch === ' ' || ch === '\t' || ch === '\r' || ch === '\n') {
      advance();
      continue;
    }

    // 块注释 /* ... */
    if (ch === '/' && text[i + 1] === '*') {
      advance();
      advance();
      while (i < len && !(text[i] === '*' && text[i + 1] === '/')) {
        advance();
      }
      if (i < len) {
        advance();
        advance();
      }
      continue;
    }

    // 行注释 // ...
    if (ch === '/' && text[i + 1] === '/') {
      while (i < len && text[i] !== '\n') {
        advance();
      }
      continue;
    }

    // 行首 C 预处理器指令 (#include / #define / # 123 "file.dts")，保留 #address-cells 属性名
    if (ch === '#' && atLineStart) {
      let probe = i + 1;
      while (probe < len && (text[probe] === ' ' || text[probe] === '\t')) probe++;
      const rest = text.slice(probe, probe + 32);
      if (PREPROC_DIRECTIVE_RE.test(rest)) {
        while (i < len && text[i] !== '\n') {
          if (text[i] === '\\' && text[i + 1] === '\n') {
            advance();
            advance();
            continue;
          }
          advance();
        }
        continue;
      }
    }

    const startLine = line;
    const startCol = col;

    // 字符串字面量
    if (ch === '"') {
      advance();
      let str = '';
      while (i < len && text[i] !== '"') {
        if (text[i] === '\\' && i + 1 < len) {
          advance();
          const esc = advance();
          if (esc === 'n') str += '\n';
          else if (esc === 't') str += '\t';
          else if (esc === 'r') str += '\r';
          else str += esc;
        } else {
          str += advance();
        }
      }
      if (i < len && text[i] === '"') advance();
      tokens.push({ kind: 'string', value: str, line: startLine, column: startCol });
      continue;
    }

    // DTS 指令 /dts-v1/ /plugin/ /memreserve/ /delete-node/ /delete-property/ /omit-if-no-ref/
    if (ch === '/' && i + 1 < len && /[a-zA-Z]/.test(text[i + 1])) {
      let dir = advance();
      while (i < len && /[a-zA-Z0-9_-]/.test(text[i])) {
        dir += advance();
      }
      if (i < len && text[i] === '/') {
        dir += advance();
      }
      tokens.push({ kind: 'ident', value: dir, line: startLine, column: startCol });
      continue;
    }

    // 单字符分隔符
    if ('/{};=,:<>[]&()|'.includes(ch)) {
      advance();
      tokens.push({ kind: 'symbol', value: ch, line: startLine, column: startCol });
      continue;
    }

    // 标识符 / 数字 / 路径片段 / 带 @ 的节点名 / #address-cells
    let word = '';
    while (i < len) {
      const c = text[i];
      if (
        c === ' ' ||
        c === '\t' ||
        c === '\r' ||
        c === '\n' ||
        '/{};=,:<>[]&()|"'.includes(c)
      ) {
        break;
      }
      word += advance();
    }
    if (word) {
      tokens.push({ kind: 'ident', value: word, line: startLine, column: startCol });
    } else {
      advance();
    }
  }

  tokens.push({ kind: 'eof', value: '', line, column: col });
  return tokens;
}

// ==================== 递归下降 DTS 解析器 ====================

class DtsParser {
  private readonly tokens: DtsToken[];
  private pos = 0;
  public readonly warnings: string[] = [];
  public readonly labelToNode = new Map<string, DtsNode>();

  constructor(tokens: DtsToken[]) {
    this.tokens = tokens;
  }

  private peek(offset = 0): DtsToken {
    const idx = this.pos + offset;
    return idx < this.tokens.length ? this.tokens[idx] : this.tokens[this.tokens.length - 1];
  }

  private next(): DtsToken {
    const tok = this.peek();
    if (this.pos < this.tokens.length - 1) this.pos++;
    return tok;
  }

  private matchSymbol(sym: string): boolean {
    const tok = this.peek();
    if (tok.kind === 'symbol' && tok.value === sym) {
      this.next();
      return true;
    }
    return false;
  }

  private skipUntilSemicolon(): void {
    let depth = 0;
    while (this.peek().kind !== 'eof') {
      const tok = this.next();
      if (tok.kind === 'symbol' && tok.value === '{') depth++;
      else if (tok.kind === 'symbol' && tok.value === '}') {
        if (depth === 0) break;
        depth--;
      } else if (tok.kind === 'symbol' && tok.value === ';' && depth === 0) {
        break;
      }
    }
  }

  public parse(): DtsNode {
    const root: DtsNode = {
      name: '/',
      fullPath: '/',
      labels: [],
      line: 1,
      endLine: 1,
      properties: new Map(),
      children: [],
    };
    const pendingOverlays: DtsNode[] = [];

    while (this.peek().kind !== 'eof') {
      const tok = this.peek();

      // 跳过顶层指令：/dts-v1/; /plugin/; /memreserve/ 0 0; /omit-if-no-ref/
      if (tok.kind === 'ident' && tok.value.startsWith('/') && tok.value.endsWith('/')) {
        const dir = this.next().value;
        if (dir === '/omit-if-no-ref/') continue;
        if (dir === '/memreserve/') {
          this.skipUntilSemicolon();
          continue;
        }
        this.matchSymbol(';');
        continue;
      }

      // 收集可能的前导标签（如 zephyr_udc0: &usbotg_fs { ... };）
      const leadingLabels: string[] = [];
      while (
        this.peek().kind === 'ident' &&
        this.peek(1).kind === 'symbol' &&
        this.peek(1).value === ':'
      ) {
        leadingLabels.push(this.next().value);
        this.next(); // consume ':'
      }

      // 根节点 `/ { ... };`
      if (this.peek().kind === 'symbol' && this.peek().value === '/') {
        const slashTok = this.next();
        if (this.matchSymbol('{')) {
          if (root.line === 1 && root.children.length === 0 && root.properties.size === 0) {
            root.line = slashTok.line;
          }
          this.parseNodeBody(root);
          this.matchSymbol(';');
          continue;
        }
      }

      // 引用覆写块 `&label { ... };`
      if (this.peek().kind === 'symbol' && this.peek().value === '&') {
        const ampTok = this.next();
        const refName = this.next().value;
        if (this.matchSymbol('{')) {
          const overlayNode: DtsNode = {
            name: refName,
            fullPath: `/&${refName}`,
            labels: [...leadingLabels, refName],
            refTarget: refName,
            line: ampTok.line,
            endLine: ampTok.line,
            properties: new Map(),
            children: [],
          };
          this.parseNodeBody(overlayNode);
          this.matchSymbol(';');
          pendingOverlays.push(overlayNode);
          continue;
        }
      }

      // 未知顶层 token，安全跳过防止死循环
      this.next();
    }

    // 合并顶层 `&ref { ... };` 覆写块到既有节点，若不存在则挂至根节点下（支持直接分析板卡原 dts）
    for (const overlay of pendingOverlays) {
      const target = overlay.refTarget ? this.labelToNode.get(overlay.refTarget) : undefined;
      if (target) {
        this.mergeNodeInto(target, overlay);
      } else {
        overlay.fullPath = `/${overlay.name}`;
        root.children.push(overlay);
        this.registerNodeLabels(overlay);
      }
    }

    return root;
  }

  private mergeNodeInto(target: DtsNode, src: DtsNode): void {
    for (const lbl of src.labels) {
      if (!target.labels.includes(lbl)) {
        target.labels.push(lbl);
        this.labelToNode.set(lbl, target);
      }
    }
    if (src.deletedProperties) {
      for (const delKey of src.deletedProperties) {
        target.properties.delete(delKey);
      }
    }
    for (const [k, prop] of src.properties.entries()) {
      target.properties.set(k, prop);
    }
    for (const child of src.children) {
      const existing = target.children.find(
        (c) => c.name === child.name && c.unitAddress === child.unitAddress
      );
      if (existing) {
        this.mergeNodeInto(existing, child);
      } else {
        this.rebaseChildPaths(child, target.fullPath);
        target.children.push(child);
        this.registerNodeLabelsRecursive(child);
      }
    }
  }

  private rebaseChildPaths(node: DtsNode, parentPath: string): void {
    const seg = node.unitAddress !== undefined ? `${node.name}@${node.unitAddress}` : node.name;
    node.fullPath = parentPath === '/' ? `/${seg}` : `${parentPath}/${seg}`;
    for (const c of node.children) {
      this.rebaseChildPaths(c, node.fullPath);
    }
  }

  private registerNodeLabels(node: DtsNode): void {
    for (const lbl of node.labels) {
      this.labelToNode.set(lbl, node);
    }
  }

  private registerNodeLabelsRecursive(node: DtsNode): void {
    this.registerNodeLabels(node);
    for (const c of node.children) {
      this.registerNodeLabelsRecursive(c);
    }
  }

  private parseNodeBody(node: DtsNode): void {
    while (this.peek().kind !== 'eof') {
      if (this.peek().kind === 'symbol' && this.peek().value === '}') {
        const closeTok = this.next();
        node.endLine = closeTok.line;
        return;
      }

      // 节点内指令 /delete-node/ /delete-property/ /omit-if-no-ref/
      if (
        this.peek().kind === 'ident' &&
        this.peek().value.startsWith('/') &&
        this.peek().value.endsWith('/')
      ) {
        const dir = this.next().value;
        if (dir === '/omit-if-no-ref/') {
          continue;
        }
        if (dir === '/delete-property/') {
          const propName = this.next().value;
          node.properties.delete(propName);
          if (!node.deletedProperties) node.deletedProperties = new Set();
          node.deletedProperties.add(propName);
          this.matchSymbol(';');
          continue;
        }
        if (dir === '/delete-node/') {
          const targetName = this.next().value;
          const idx = node.children.findIndex(
            (c) => c.name === targetName || c.labels.includes(targetName)
          );
          if (idx >= 0) node.children.splice(idx, 1);
          this.matchSymbol(';');
          continue;
        }
        this.skipUntilSemicolon();
        continue;
      }

      // 收集标签 `lbl1: lbl2: ...`
      const labels: string[] = [];
      while (
        this.peek().kind === 'ident' &&
        this.peek(1).kind === 'symbol' &&
        this.peek(1).value === ':'
      ) {
        labels.push(this.next().value);
        this.next(); // consume ':'
      }

      if (this.peek().kind !== 'ident') {
        if (this.peek().kind === 'symbol' && this.peek().value === '}') {
          const closeTok = this.next();
          node.endLine = closeTok.line;
          return;
        }
        this.next();
        continue;
      }

      const nameTok = this.next();
      const rawName = nameTok.value;

      // 子节点：`name[@addr] { ... };`
      if (this.peek().kind === 'symbol' && this.peek().value === '{') {
        this.next(); // consume '{'
        const atIdx = rawName.indexOf('@');
        const baseName = atIdx >= 0 ? rawName.slice(0, atIdx) : rawName;
        const unitAddress = atIdx >= 0 ? rawName.slice(atIdx + 1) : undefined;
        const fullPath = node.fullPath === '/' ? `/${rawName}` : `${node.fullPath}/${rawName}`;

        const child: DtsNode = {
          name: baseName,
          unitAddress,
          fullPath,
          labels,
          line: nameTok.line,
          endLine: nameTok.line,
          properties: new Map(),
          children: [],
        };
        this.parseNodeBody(child);
        this.matchSymbol(';');

        // 如果同名子节点已存在则合并，否则追加
        const existing = node.children.find(
          (c) => c.name === child.name && c.unitAddress === child.unitAddress
        );
        if (existing) {
          this.mergeNodeInto(existing, child);
        } else {
          node.children.push(child);
          this.registerNodeLabels(child);
        }
        continue;
      }

      // 属性赋值：`prop = value;`
      if (this.matchSymbol('=')) {
        const prop = this.parsePropertyValue(rawName, nameTok.line);
        node.properties.set(rawName, prop);
        continue;
      }

      // 布尔属性：`prop;`
      if (this.matchSymbol(';')) {
        node.properties.set(rawName, {
          name: rawName,
          line: nameTok.line,
          rawValue: '',
          isBoolean: true,
          strings: [],
          cellGroups: [],
          phandles: [],
        });
        continue;
      }

      // 异常恢复：跳至分号
      this.skipUntilSemicolon();
    }
  }

  private parsePropertyValue(propName: string, propLine: number): DtsProperty {
    const strings: string[] = [];
    const cellGroups: string[][] = [];
    const phandles: string[] = [];
    const rawParts: string[] = [];

    while (this.peek().kind !== 'eof') {
      const tok = this.peek();
      if (tok.kind === 'symbol' && tok.value === ';') {
        this.next();
        break;
      }
      if (tok.kind === 'symbol' && tok.value === '}') {
        // 缺少分号时安全止损，不吞掉闭合大括号
        break;
      }

      if (tok.kind === 'string') {
        const s = this.next().value;
        strings.push(s);
        rawParts.push(`"${s}"`);
        continue;
      }

      if (tok.kind === 'symbol' && tok.value === '<') {
        this.next(); // consume '<'
        const cells: string[] = [];
        const rawCellTokens: string[] = [];
        while (this.peek().kind !== 'eof') {
          const cur = this.peek();
          if (cur.kind === 'symbol' && cur.value === '>') {
            this.next();
            break;
          }
          if (cur.kind === 'symbol' && cur.value === ';') {
            break;
          }
          if (cur.kind === 'symbol' && cur.value === '&') {
            this.next();
            if (this.peek().kind === 'ident') {
              const ref = this.next().value;
              phandles.push(ref);
              cells.push(`&${ref}`);
              rawCellTokens.push(`&${ref}`);
            } else if (this.peek().kind === 'symbol' && this.peek().value === '{') {
              // 路径引用 &{/soc/foo}
              this.next();
              let pathRef = '';
              while (this.peek().kind !== 'eof' && !(this.peek().kind === 'symbol' && this.peek().value === '}')) {
                pathRef += this.next().value;
              }
              this.matchSymbol('}');
              cells.push(`&{${pathRef}}`);
              rawCellTokens.push(`&{${pathRef}}`);
            }
            continue;
          }
          if (cur.kind === 'symbol' && cur.value === '(') {
            // 括号表达式作为一个完整 cell（例如 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)）
            const expr = this.readParenExpression();
            cells.push(expr);
            rawCellTokens.push(expr);
            continue;
          }
          if (cur.kind === 'ident') {
            const identTok = this.next();
            let val = identTok.value;
            // 仅当为合法标识符宏名（非纯数字）且与 '(' 同行紧邻时才按函数式宏拼接，
            // 避免把 `<&gpioa 0 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>` 中的引脚号 0 误拼成 `0(...)`
            const isMacroName = /^[A-Za-z_][A-Za-z0-9_]*$/.test(val);
            const nextTok = this.peek();
            if (
              isMacroName &&
              nextTok.kind === 'symbol' &&
              nextTok.value === '(' &&
              nextTok.line === identTok.line &&
              nextTok.column === identTok.column + val.length
            ) {
              val += this.readParenExpression();
            }
            cells.push(val);
            rawCellTokens.push(val);
            continue;
          }
          rawCellTokens.push(this.next().value);
        }
        cellGroups.push(cells);
        rawParts.push(`<${rawCellTokens.join(' ')}>`);
        continue;
      }

      if (tok.kind === 'symbol' && tok.value === '[') {
        this.next();
        const bytes: string[] = [];
        while (this.peek().kind !== 'eof' && !(this.peek().kind === 'symbol' && this.peek().value === ']')) {
          bytes.push(this.next().value);
        }
        this.matchSymbol(']');
        rawParts.push(`[${bytes.join(' ')}]`);
        continue;
      }

      if (tok.kind === 'symbol' && tok.value === '&') {
        this.next();
        if (this.peek().kind === 'ident') {
          const ref = this.next().value;
          phandles.push(ref);
          rawParts.push(`&${ref}`);
        }
        continue;
      }

      rawParts.push(this.next().value);
    }

    return {
      name: propName,
      line: propLine,
      rawValue: rawParts.join(' '),
      isBoolean: false,
      strings,
      cellGroups,
      phandles,
    };
  }

  private readParenExpression(): string {
    let out = '';
    let depth = 0;
    while (this.peek().kind !== 'eof') {
      const t = this.next();
      if (t.kind === 'symbol' && t.value === '(') {
        depth++;
        out += '(';
      } else if (t.kind === 'symbol' && t.value === ')') {
        depth--;
        out += ')';
        if (depth <= 0) break;
      } else {
        out += (out.endsWith('(') || out === '' ? '' : ' ') + t.value;
      }
    }
    return out;
  }
}

/** 零外部依赖解析 Zephyr DTS / 展平 `zephyr.dts` 文本为节点树 */
export function parseDeviceTree(dtsText: string): ParsedDeviceTree {
  const tokens = tokenizeDts(dtsText);
  const parser = new DtsParser(tokens);
  const root = parser.parse();
  return {
    root,
    labelToNode: parser.labelToNode,
    warnings: parser.warnings,
  };
}

// ==================== 频率/引脚/外设分类辅助 ====================

function parseNumericToken(token: string | undefined): number | undefined {
  if (!token) return undefined;
  const trimmed = token.trim().replace(/[uUlL]+$/, '');
  if (/^0x[0-9a-fA-F]+$/i.test(trimmed)) {
    return Number.parseInt(trimmed, 16);
  }
  if (/^\d+$/.test(trimmed)) {
    return Number.parseInt(trimmed, 10);
  }
  const freqM = trimmed.match(/^DT_FREQ_M\(\s*(\d+)\s*\)$/);
  if (freqM) return Number.parseInt(freqM[1], 10) * 1_000_000;
  const freqK = trimmed.match(/^DT_FREQ_K\(\s*(\d+)\s*\)$/);
  if (freqK) return Number.parseInt(freqK[1], 10) * 1_000;
  if (trimmed === 'I2C_BITRATE_STANDARD') return 100_000;
  if (trimmed === 'I2C_BITRATE_FAST') return 400_000;
  if (trimmed === 'I2C_BITRATE_FAST_PLUS') return 1_000_000;
  if (trimmed === 'I2C_BITRATE_HIGH') return 3_400_000;
  return undefined;
}

function formatFrequency(hz: number, isBitrate = false): string {
  if (isBitrate) {
    if (hz >= 1_000_000 && hz % 1_000_000 === 0) return `${hz / 1_000_000} Mbps`;
    if (hz >= 1_000_000) return `${Number((hz / 1_000_000).toFixed(2))} Mbps`;
    if (hz >= 1_000 && hz % 1_000 === 0) return `${hz / 1_000} kbps`;
    return `${hz} bps`;
  }
  if (hz >= 1_000_000 && hz % 1_000_000 === 0) return `${hz / 1_000_000} MHz`;
  if (hz >= 1_000_000) return `${Number((hz / 1_000_000).toFixed(2))} MHz`;
  if (hz >= 1_000 && hz % 1_000 === 0) return `${hz / 1_000} kHz`;
  return `${hz} Hz`;
}

function extractFirstNumber(node: DtsNode, propName: string): number | undefined {
  const prop = node.properties.get(propName);
  if (!prop || prop.cellGroups.length === 0 || prop.cellGroups[0].length === 0) return undefined;
  return parseNumericToken(prop.cellGroups[0][0]);
}

function extractInterruptNumbers(node: DtsNode): number[] {
  const prop = node.properties.get('interrupts');
  if (!prop) return [];
  const irqs: number[] = [];
  for (const group of prop.cellGroups) {
    // ARM NVIC interrupts 通常按 <irq priority> 成对出现
    for (let i = 0; i < group.length; i += 2) {
      const n = parseNumericToken(group[i]);
      if (n !== undefined) irqs.push(n);
    }
  }
  return irqs;
}

/** 从 pinctrl phandle 名称（如 `spi1_sck_pa5`, `spi2_miso_pc2_c`, `usart1_tx_pa9`）解析端口与引脚 */
export function parsePinFromPinctrlRef(
  refName: string,
  pinctrlNode?: DtsNode
): { pin: string; port: string; pinNumber: number; signal: string } | null {
  const m = refName.match(/^(.+?)_p([a-k])(\d{1,2})(?:_[a-z0-9]+)?$/i);
  if (m) {
    const prefix = m[1];
    const port = m[2].toUpperCase();
    const pinNumber = Number.parseInt(m[3], 10);
    if (pinNumber >= 0 && pinNumber <= 15) {
      // 从前缀剥离外设名提取功能信号名：例如 spi1_sck -> SCK, usb_otg_fs_dm -> DM, tim5_ch1 -> CH1
      const parts = prefix.split('_').filter(Boolean);
      let signal = parts[parts.length - 1]?.toUpperCase() || prefix.toUpperCase();
      if (parts.length >= 2 && /^(ch\d+n?|in\d+|etr|bkin\d*)$/i.test(parts[parts.length - 1])) {
        signal = parts[parts.length - 1].toUpperCase();
      } else if (parts.length >= 2 && /^(tx|rx|sck|miso|mosi|nss|sda|scl|dm|dp|sof|id|vbus|cts|rts|ck)$/i.test(parts[parts.length - 1])) {
        signal = parts[parts.length - 1].toUpperCase();
      }
      return {
        pin: `P${port}${pinNumber}`,
        port,
        pinNumber,
        signal,
      };
    }
  }

  // 兜底：若 pinctrl 节点中存在文本形式 STM32_PINMUX('A', 5, AF5)
  const pinmuxProp = pinctrlNode?.properties.get('pinmux');
  if (pinmuxProp) {
    const raw = pinmuxProp.rawValue;
    const pm = raw.match(/STM32_PINMUX\(\s*'?([A-K])'?\s*,\s*(\d{1,2})/i);
    if (pm) {
      const port = pm[1].toUpperCase();
      const pinNumber = Number.parseInt(pm[2], 10);
      if (pinNumber >= 0 && pinNumber <= 15) {
        return {
          pin: `P${port}${pinNumber}`,
          port,
          pinNumber,
          signal: refName.toUpperCase(),
        };
      }
    }
  }

  return null;
}

/** 从 `gpios` / `*-gpios` 属性解析出全部物理引脚 */
function extractGpioPinsFromProperty(
  prop: DtsProperty
): Array<{ pin: string; port: string; pinNumber: number; gpioPortRef: string }> {
  const out: Array<{ pin: string; port: string; pinNumber: number; gpioPortRef: string }> = [];
  for (const group of prop.cellGroups) {
    for (let i = 0; i < group.length; i++) {
      const tok = group[i];
      if (!tok.startsWith('&')) continue;
      const ref = tok.slice(1);
      const gm = ref.match(/^gpio([a-k])$/i);
      if (!gm) continue;
      const pinNum = parseNumericToken(group[i + 1]);
      if (pinNum === undefined || pinNum < 0 || pinNum > 15) continue;
      const port = gm[1].toUpperCase();
      out.push({
        pin: `P${port}${pinNum}`,
        port,
        pinNumber: pinNum,
        gpioPortRef: ref,
      });
    }
  }
  return out;
}

const INFRASTRUCTURE_NODE_NAMES = new Set([
  '/',
  'chosen',
  'aliases',
  'cpus',
  'cpu',
  'soc',
  'memory',
  'sram',
  'ccm',
  'dtcm',
  'itcm',
  'backup_sram',
  'clocks',
  'rcc',
  'pll',
  'pll2',
  'pll3',
  'pwr',
  'pinctrl',
  'pin-controller',
  'nvic',
  'interrupt-controller',
  'systick',
  'timer',
  'flash-controller',
  'flash',
  'partitions',
  'partition',
  'dma',
  'dmamux',
  'exti',
  'syscfg',
  'vref',
  'smbus',
]);

function isInfrastructureNode(node: DtsNode): boolean {
  const lowerName = node.name.toLowerCase();
  if (INFRASTRUCTURE_NODE_NAMES.has(lowerName)) return true;
  if (/^gpio[a-k]$/.test(lowerName)) return true;
  if (/^clk_/.test(lowerName)) return true;
  if (/^dma\d+$/.test(lowerName) || /^dmamux\d+$/.test(lowerName)) return true;
  if (/^cpu@\d+$/.test(lowerName) || /^sram\d*$/.test(lowerName)) return true;

  const compats = node.properties.get('compatible')?.strings ?? [];
  for (const c of compats) {
    if (
      c.includes('pinctrl') ||
      c.includes('stm32-gpio') ||
      c.includes('stm32-dma') ||
      c.includes('stm32-dmamux') ||
      c.includes('stm32-rcc') ||
      c.includes('fixed-clock') ||
      c.includes('stm32-pll') ||
      c.includes('stm32-hse') ||
      c.includes('stm32-pwr') ||
      c.includes('stm32-exti') ||
      c.includes('fixed-partitions') ||
      c.includes('soc-nv-flash') ||
      c.includes('mmio-sram') ||
      c.includes('arm,cortex-m') ||
      c.includes('arm,v7m-nvic') ||
      c.includes('arm,armv7m-systick') ||
      c.includes('st,stm32-flash-controller') ||
      c.includes('st,stm32-nv-flash') ||
      c.includes('st,stm32-clock')
    ) {
      return true;
    }
  }
  return false;
}

function classifyPeripheral(node: DtsNode): PeripheralCategory {
  const compats = (node.properties.get('compatible')?.strings ?? []).map((c) => c.toLowerCase());
  const idText = [node.name, ...node.labels].join(' ').toLowerCase();

  if (compats.some((c) => c.includes('cdc-acm') || c.includes('usb') || c.includes('otg')) || /\busb/i.test(idText)) {
    return 'USB';
  }
  if (compats.some((c) => c.includes('spi')) || /\bspi\d+\b/.test(idText)) {
    return 'SPI';
  }
  if (compats.some((c) => c.includes('can') || c.includes('fdcan') || c.includes('bxcan')) || /\b(?:fd)?can\d+\b/.test(idText)) {
    return 'CAN';
  }
  if (compats.some((c) => c.includes('uart') || c.includes('usart')) || /\b(?:u?s?art|lpuart)\d+\b/.test(idText)) {
    return 'UART';
  }
  if (compats.some((c) => c.includes('i2c')) || /\bi2c\d+\b/.test(idText)) {
    return 'I2C';
  }
  if (
    compats.some((c) => c.includes('pwm') || c.includes('timers') || c.includes('counter')) ||
    /\b(?:timers?|pwm)\d*\b/.test(idText)
  ) {
    return 'TIM/PWM';
  }
  if (compats.some((c) => c.includes('adc')) || /\badc\d+\b/.test(idText)) {
    return 'ADC';
  }
  if (
    compats.some(
      (c) =>
        c.includes('gpio-leds') ||
        c.includes('gpio-keys') ||
        c.includes('regulator-fixed') ||
        c.includes('bmi08') ||
        c.includes('ist8310') ||
        c.includes('icm') ||
        c.includes('mpu') ||
        c.includes('sensor') ||
        c.includes('motor') ||
        c.includes('led') ||
        c.includes('ws2812')
    ) ||
    /\b(?:leds?|buttons?|keys?|imu|gyro|accel|mag|power_en)\b/.test(idText)
  ) {
    return 'GPIO/Sensor';
  }
  return 'Other';
}

function getPreferredDisplayName(node: DtsNode): string {
  const bestLabel = node.labels[0];
  if (bestLabel) {
    if (/^(?:spi|i2c|usart|uart|lpuart|can|fdcan|adc|dac|tim|timers|pwm|iwdg|wwdg|rtc|rng|usbotg)/i.test(bestLabel)) {
      return bestLabel.toUpperCase();
    }
    return bestLabel;
  }
  if (/^(?:spi|i2c|usart|uart|lpuart|can|fdcan|adc|dac|tim|timers|pwm|iwdg|wwdg|rtc|rng|usbotg)/i.test(node.name)) {
    return node.name.toUpperCase();
  }
  return node.name;
}

function getNodeStatus(node: DtsNode): 'okay' | 'disabled' | 'none' {
  const prop = node.properties.get('status');
  if (!prop || prop.strings.length === 0) return 'none';
  const val = prop.strings[0].toLowerCase();
  if (val === 'okay' || val === 'ok') return 'okay';
  return 'disabled';
}

function isBusCategory(cat: PeripheralCategory): boolean {
  return cat === 'SPI' || cat === 'I2C' || cat === 'CAN' || cat === 'UART' || cat === 'USB' || cat === 'TIM/PWM';
}

function formatGpioSignalName(propName: string, pinNumber: number): string {
  if (propName === 'cs-gpios') return 'CS';
  if (propName === 'int-gpios' || propName === 'irq-gpios' || propName === 'drdy-gpios') {
    return `INT (EXTI${pinNumber})`;
  }
  if (propName === 'reset-gpios') return 'RESET';
  if (propName === 'enable-gpios' || propName === 'supply-gpios') return 'ENABLE';
  if (propName === 'gpios') return 'GPIO';
  return propName.replace(/-gpios$/, '').toUpperCase();
}

function extractDmasFromNode(
  node: DtsNode,
  peripheralName: string,
  category: PeripheralCategory
): DmaAssignment[] {
  const dmasProp = node.properties.get('dmas');
  if (!dmasProp) return [];
  const dmaNames = node.properties.get('dma-names')?.strings ?? [];
  const results: DmaAssignment[] = [];
  let dmaIdx = 0;

  for (const group of dmasProp.cellGroups) {
    let i = 0;
    while (i < group.length) {
      if (!group[i].startsWith('&')) {
        i++;
        continue;
      }
      const ctrlRaw = group[i].slice(1);
      if (!/^(?:dma\d+|dmamux\d+|bdma\d*|mdma\d*)$/i.test(ctrlRaw)) {
        i++;
        continue;
      }
      // 收集直到下一个 `&` 前的全部参数
      let nextRef = i + 1;
      while (nextRef < group.length && !group[nextRef].startsWith('&')) {
        nextRef++;
      }
      const args = group.slice(i + 1, nextRef);
      const stream = parseNumericToken(args[0]) ?? 0;
      const channel = parseNumericToken(args[1]) ?? 0;
      const flags = args.slice(2).join(' ') || undefined;

      const controller = ctrlRaw.toUpperCase();
      const resourceKey = `${ctrlRaw.toLowerCase()}:stream${stream}`;
      let directionName = dmaNames[dmaIdx];
      if (!directionName && flags) {
        if (/TX/i.test(flags)) directionName = 'tx';
        else if (/RX/i.test(flags)) directionName = 'rx';
      }

      results.push({
        controller,
        stream,
        channel,
        resourceKey,
        directionName,
        flags,
        peripheral: peripheralName,
        peripheralPath: node.fullPath,
        category,
        line: dmasProp.line,
      });

      dmaIdx++;
      i = nextRef;
    }
  }

  return results;
}

function extractPinctrlPinsFromNode(
  node: DtsNode,
  labelToNode: Map<string, DtsNode>,
  peripheralName: string,
  category: PeripheralCategory,
  parentPeripheral?: string
): PinAssignment[] {
  const out: PinAssignment[] = [];
  const seenRefs = new Set<string>();

  for (const [propName, prop] of node.properties.entries()) {
    if (!/^pinctrl-\d+$/.test(propName)) continue;
    for (const ref of prop.phandles) {
      if (seenRefs.has(ref)) continue;
      seenRefs.add(ref);
      const pinctrlDef = labelToNode.get(ref);
      const parsed = parsePinFromPinctrlRef(ref, pinctrlDef);
      if (!parsed) continue;
      out.push({
        pin: parsed.pin,
        port: parsed.port,
        pinNumber: parsed.pinNumber,
        peripheral: peripheralName,
        parentPeripheral,
        peripheralPath: node.fullPath,
        category,
        signal: parsed.signal,
        source: 'pinctrl',
        sourceRef: ref,
        line: prop.line,
        pinctrlDefLine: pinctrlDef?.line,
      });
    }
  }
  return out;
}

function extractGpioAssignmentsFromNode(
  node: DtsNode,
  peripheralName: string,
  category: PeripheralCategory,
  parentPeripheral?: string
): PinAssignment[] {
  const out: PinAssignment[] = [];
  for (const [propName, prop] of node.properties.entries()) {
    if (propName !== 'gpios' && !propName.endsWith('-gpios')) continue;
    const pins = extractGpioPinsFromProperty(prop);
    for (const gp of pins) {
      out.push({
        pin: gp.pin,
        port: gp.port,
        pinNumber: gp.pinNumber,
        peripheral: peripheralName,
        parentPeripheral,
        peripheralPath: node.fullPath,
        category,
        signal: formatGpioSignalName(propName, gp.pinNumber),
        source: 'gpio',
        sourceRef: `${propName} (&${gp.gpioPortRef} ${gp.pinNumber})`,
        line: prop.line,
      });
    }
  }
  return out;
}

function formatDmaSummary(dmas: readonly DmaAssignment[]): string {
  if (dmas.length === 0) return 'No DMA';
  const byCtrl = new Map<string, number[]>();
  for (const d of dmas) {
    const arr = byCtrl.get(d.controller) ?? [];
    arr.push(d.stream);
    byCtrl.set(d.controller, arr);
  }
  return Array.from(byCtrl.entries())
    .map(([ctrl, streams]) => `${ctrl} Stream${streams.join('/')}`)
    .join(', ');
}

function buildPeripheralSummary(info: Omit<PeripheralInfo, 'summary'>): string {
  const details: string[] = [];

  if (info.category === 'CAN') {
    if (info.frequencyHz) details.push(formatFrequency(info.frequencyHz, true));
  } else if (info.category === 'UART') {
    if (info.frequencyHz) details.push(formatFrequency(info.frequencyHz, true));
    if (info.dmas.length > 0) details.push(formatDmaSummary(info.dmas));
  } else if (info.category === 'SPI' || info.category === 'I2C') {
    const childFreqs = info.children
      .map((c) => c.maxFrequencyHz)
      .filter((f): f is number => f !== undefined && f > 0);
    const freq = info.frequencyHz ?? (childFreqs.length > 0 ? Math.max(...childFreqs) : undefined);
    if (freq) details.push(formatFrequency(freq));
    details.push(formatDmaSummary(info.dmas));
    const extiHints = info.children.flatMap((c) => c.intPins);
    if (extiHints.length > 0) {
      details.push(extiHints.join(' / '));
    }
  } else {
    if (info.frequencyHz) details.push(formatFrequency(info.frequencyHz));
    if (info.dmas.length > 0) details.push(formatDmaSummary(info.dmas));
  }

  const childPart =
    info.children.length > 0
      ? ` -> ${info.children.map((c) => c.label || c.name).join(' / ')}`
      : '';
  const detailPart = details.length > 0 ? ` (${details.join(', ')})` : '';
  return `${info.displayName}${childPart}${detailPart}`;
}

function resolveBoardMeta(board: string): { mcu: string; typicalInterfaces: string[] } {
  const spec = BOARD_SPECS[board as SupportedBoardId];
  if (spec) {
    if (spec.id === 'robomaster_board_c') {
      return {
        mcu: spec.mcu,
        typicalInterfaces: ['2x CAN (1 Mbps)', 'BMI088 IMU (SPI1)', 'IST8310 Mag (I2C3)', 'USART1/3(SBUS)/6', 'USB OTG FS', 'TIM5 RGB / TIM10 Heater'],
      };
    }
    if (spec.id === 'robomaster_board_a') {
      return {
        mcu: spec.mcu,
        typicalInterfaces: ['2x CAN (1 Mbps)', 'MPU6500 IMU (SPI5)', 'USART1/2/3/6', 'USB OTG FS', 'TIM PWM Outputs'],
      };
    }
    return {
      mcu: spec.mcu,
      typicalInterfaces: ['3x FDCAN (CAN-FD)', 'BMI088 IMU (SPI2 + DMAMUX)', 'WS2812 RGB (SPI6)', 'USART1/7/10', 'USB OTG HS/FS', 'Dual XT30 Power En'],
    };
  }
  return {
    mcu: board,
    typicalInterfaces: ['SPI', 'CAN', 'UART', 'I2C', 'TIM/PWM', 'USB'],
  };
}

// ==================== 主入口：analyzeDeviceTreePinout ====================

/**
 * 分析 Zephyr 展平设备树 (`zephyr.dts`) 中的启用外设、物理引脚占用、DMA 分配及硬件冲突
 */
export function analyzeDeviceTreePinout(
  dtsText: string,
  board: string,
  options?: AnalyzePinoutOptions
): PinoutAnalysisReport {
  const parsed = parseDeviceTree(dtsText);
  const warnings = [...parsed.warnings];

  const boardMeta = resolveBoardMeta(board);
  const inferredMcu = options?.mcuHint || (BOARD_SPECS[board as SupportedBoardId]?.mcu) || inferMcuFromDtsText(dtsText);
  const mcuName = inferredMcu || boardMeta.mcu;
  const packageSpec = resolveMcuPackage(board, mcuName, options?.packageIndex);
  const gpioToPackagePos = buildGpioToPackagePosMap(packageSpec);

  const peripherals: PeripheralInfo[] = [];
  const allPins: PinAssignment[] = [];
  const allDmas: DmaAssignment[] = [];
  let disabledPeripheralCount = 0;

  // 递归遍历节点树，严格按有效状态（祖先 disabled 则整棵子树禁用）提取启用外设及其子节点
  const visitNode = (node: DtsNode, parentBus?: PeripheralInfo): void => {
    const status = getNodeStatus(node);
    if (status === 'disabled') {
      if (!isInfrastructureNode(node) && node.fullPath !== '/' && node.name !== 'soc') {
        disabledPeripheralCount++;
      }
      // 显式 disabled 的外设及其子树均跳过，不计入引脚占用与冲突
      return;
    }

    // 根节点或容器节点（soc）继续向下遍历
    if (node.fullPath === '/' || node.name === 'soc') {
      for (const child of node.children) {
        visitNode(child, undefined);
      }
      return;
    }

    if (isInfrastructureNode(node)) {
      return;
    }

    const compatProp = node.properties.get('compatible');
    const compats = compatProp?.strings ?? [];
    const hasPinctrl = Array.from(node.properties.keys()).some((k) => /^pinctrl-\d+$/.test(k));
    const hasGpio = Array.from(node.properties.keys()).some((k) => k === 'gpios' || k.endsWith('-gpios'));
    const hasDma = node.properties.has('dmas');
    const hasChildren = node.children.length > 0;

    // 若当前已位于启用总线（SPI/I2C/USB/TIM/GPIO组）下，作为总线子设备汇总并记录其引脚
    if (parentBus) {
      const effectiveStatus: 'okay' | 'implicit-okay' =
        status === 'okay'
          ? 'okay'
          : parentBus.status === 'okay'
            ? 'okay'
            : 'implicit-okay';
      const childLabel = node.labels[0] || node.name;
      const childPins = [
        ...extractPinctrlPinsFromNode(node, parsed.labelToNode, childLabel, parentBus.category, parentBus.displayName),
        ...extractGpioAssignmentsFromNode(node, childLabel, parentBus.category, parentBus.displayName),
      ].map((p) => ({
        ...p,
        status: effectiveStatus,
        packagePosition: gpioToPackagePos.get(p.pin.toUpperCase())?.pos,
      }));
      const childDmas = extractDmasFromNode(node, childLabel, parentBus.category);

      // 例如 timers5 下的 pwm5：将 pinctrl/dma 直接并入父外设视图，并保留自身子节点标识
      parentBus.pins.push(...childPins);
      parentBus.dmas.push(...childDmas);
      allPins.push(...childPins);
      allDmas.push(...childDmas);

      const intPins = childPins
        .filter((p) => p.signal.startsWith('INT'))
        .map((p) => `${p.pin} EXTI${p.pinNumber}`);
      const gpioPins = childPins
        .filter((p) => p.source === 'gpio' && !p.signal.startsWith('INT'))
        .map((p) => `${p.pin} (${p.signal})`);

      const regProp = node.properties.get('reg');
      const maxFreq =
        extractFirstNumber(node, 'spi-max-frequency') ??
        extractFirstNumber(node, 'clock-frequency');

      parentBus.children.push({
        name: node.name,
        label: node.labels[0],
        compatible: compats[0],
        reg: regProp?.rawValue,
        maxFrequencyHz: maxFreq,
        intPins,
        gpioPins,
        line: node.line,
      });

      // 继续向下收集深层子节点（若有）
      for (const grandChild of node.children) {
        if (getNodeStatus(grandChild) !== 'disabled') {
          visitNode(grandChild, parentBus);
        }
      }
      return;
    }

    // 顶层/SoC 外设：必须显式 status = "okay"，或者是带有 GPIO/兼容性的板级设备组（如 gpio-leds / gpio-keys / power_en）
    const isBoardDeviceGroup =
      status === 'none' &&
      (compats.some((c) => c === 'gpio-leds' || c === 'gpio-keys' || c === 'pwm-leds' || c === 'regulator-fixed') ||
        hasGpio ||
        (hasChildren && node.children.some((c) => Array.from(c.properties.keys()).some((k) => k === 'gpios' || k.endsWith('-gpios')))));

    if (status !== 'okay' && !isBoardDeviceGroup) {
      return;
    }

    const effectiveStatus: 'okay' | 'implicit-okay' = status === 'okay' ? 'okay' : 'implicit-okay';
    const category = classifyPeripheral(node);
    const displayName = getPreferredDisplayName(node);
    const freqHz =
      extractFirstNumber(node, 'bitrate') ??
      extractFirstNumber(node, 'current-speed') ??
      extractFirstNumber(node, 'clock-frequency') ??
      extractFirstNumber(node, 'spi-max-frequency');

    const pins = [
      ...extractPinctrlPinsFromNode(node, parsed.labelToNode, displayName, category),
      ...extractGpioAssignmentsFromNode(node, displayName, category),
    ].map((p) => ({
      ...p,
      status: effectiveStatus,
      packagePosition: gpioToPackagePos.get(p.pin.toUpperCase())?.pos,
    }));
    const dmas = extractDmasFromNode(node, displayName, category);

    // 若既无 pinctrl、无 gpio、无 dma、无子节点且不属于重要外设，但显式 status="okay"（如 rng/rtc/iwdg），仍纳入启用外设清单
    if (status === 'none' && !hasPinctrl && !hasGpio && !hasDma && !hasChildren) {
      return;
    }

    const periph: PeripheralInfo = {
      name: node.name,
      displayName,
      label: node.labels[0],
      path: node.fullPath,
      category,
      compatible: compats,
      status: effectiveStatus,
      line: node.line,
      frequencyHz: freqHz,
      interrupts: extractInterruptNumbers(node),
      pins,
      dmas,
      children: [],
      summary: '',
    };

    allPins.push(...pins);
    allDmas.push(...dmas);

    if (hasChildren && (isBusCategory(category) || category === 'GPIO/Sensor')) {
      for (const child of node.children) {
        visitNode(child, periph);
      }
    }

    periph.summary = buildPeripheralSummary(periph);
    peripherals.push(periph);
  };

  visitNode(parsed.root);

  // 校验启用引脚是否存在于当前物理封装中
  if (packageSpec && gpioToPackagePos.size > 0) {
    const warnedMissing = new Set<string>();
    for (const pa of allPins) {
      const upper = pa.pin.toUpperCase();
      if (!gpioToPackagePos.has(upper) && !warnedMissing.has(upper)) {
        warnedMissing.add(upper);
        warnings.push(
          `启用外设 ${pa.peripheral} 引用了物理引脚 ${upper} (L${pa.line})，但 ${mcuName} (${packageSpec.displayName}) 封装不存在该 GPIO 引脚！`
        );
      }
    }
  }

  // ==================== 冲突检测（仅针对有效启用 status="okay" / 隐式 okay 节点） ====================
  const conflicts: PinoutConflict[] = [];

  // 1. 物理引脚冲突检测：同一物理引脚被 >=2 个不同启用逻辑所有者占用
  const pinsByPhysical = new Map<string, PinAssignment[]>();
  for (const pa of allPins) {
    const arr = pinsByPhysical.get(pa.pin) ?? [];
    arr.push(pa);
    pinsByPhysical.set(pa.pin, arr);
  }

  for (const [pin, usages] of pinsByPhysical.entries()) {
    if (usages.length < 2) continue;
    // 去重完全相同的外设重复声明
    const uniqueOwners = new Map<string, PinAssignment>();
    for (const u of usages) {
      const ownerKey = `${u.peripheralPath}::${u.peripheral}`;
      if (!uniqueOwners.has(ownerKey)) {
        uniqueOwners.set(ownerKey, u);
      }
    }
    const participants = Array.from(uniqueOwners.values());
    if (participants.length < 2) continue;

    // 排除父总线与其直接子设备间的共享声明（例如 spi1 与其子节点）
    const distinctRoots = new Set(participants.map((p) => p.parentPeripheral || p.peripheral));
    // 如果同一父总线下的两个不同子设备抢占同一个引脚（如两个传感器都用 PC4 作为 int-gpios），同样是真冲突！
    const isParentChildOnly =
      distinctRoots.size === 1 &&
      participants.some((p) => !p.parentPeripheral) &&
      participants.every((p) => p.peripheral === Array.from(distinctRoots)[0] || p.parentPeripheral === Array.from(distinctRoots)[0]);
    if (isParentChildOnly) continue;

    const pkgPos = gpioToPackagePos.get(pin.toUpperCase())?.pos;
    const pinLabel = pkgPos ? `${pin} (${packageSpec?.kind === 'BGA' ? '球位 ' : '脚 '}${pkgPos})` : pin;
    const ownerDesc = participants
      .map((p) => {
        const stTag = p.status === 'implicit-okay' ? '默认 okay' : 'status="okay"';
        return `${p.peripheral}[${stTag}](${p.signal}, L${p.line})`;
      })
      .join(' 与 ');
    conflicts.push({
      kind: 'pin-conflict',
      severity: 'error',
      resource: pin,
      participants: participants.map((p) => ({
        peripheral: p.peripheral,
        path: p.peripheralPath,
        signal: p.signal,
        line: p.line,
        status: p.status ?? 'okay',
      })),
      message: `启用引脚冲突：${pinLabel} 被 ${ownerDesc} 同时占用`,
      suggestion: `请检查设备树 overlay，将其中一个启用外设的 ${pin} 映射改至空闲引脚，或将未使用的外设/LED 节点显式设为 status = "disabled"。`,
    });
  }

  // 2. DMA Controller + Stream 冲突检测
  const dmasByResource = new Map<string, DmaAssignment[]>();
  for (const dma of allDmas) {
    const arr = dmasByResource.get(dma.resourceKey) ?? [];
    arr.push(dma);
    dmasByResource.set(dma.resourceKey, arr);
  }

  for (const [, usages] of dmasByResource.entries()) {
    if (usages.length < 2) continue;
    const first = usages[0];
    const resourceLabel = `${first.controller} Stream${first.stream}`;
    const ownerDesc = usages
      .map((d) => `${d.peripheral}${d.directionName ? `.${d.directionName}` : ''}(Ch${d.channel}, L${d.line})`)
      .join(' 与 ');

    conflicts.push({
      kind: 'dma-conflict',
      severity: 'error',
      resource: resourceLabel,
      participants: usages.map((d) => ({
        peripheral: d.peripheral,
        path: d.peripheralPath,
        signal: d.directionName ? `DMA ${d.directionName.toUpperCase()} (Ch${d.channel})` : `DMA Ch${d.channel}`,
        line: d.line,
      })),
      message: `DMA 通道冲突：${resourceLabel} 被 ${ownerDesc} 同时占用`,
      suggestion: `请参考 STM32 DMA 请求映射表，在 app.overlay 中将其中一个外设的 dmas 切换至空闲的 ${first.controller} Stream/Channel，或对低速外设关闭 DMA。`,
    });
  }

  // ==================== 汇总与健康评分 ====================
  const categoryCounts: Record<PeripheralCategory, number> = {
    SPI: 0,
    CAN: 0,
    UART: 0,
    I2C: 0,
    'TIM/PWM': 0,
    ADC: 0,
    USB: 0,
    'GPIO/Sensor': 0,
    Other: 0,
  };
  for (const p of peripherals) {
    categoryCounts[p.category]++;
  }

  const pinConflictCount = conflicts.filter((c) => c.kind === 'pin-conflict').length;
  const dmaConflictCount = conflicts.filter((c) => c.kind === 'dma-conflict').length;
  const healthScore = Math.max(
    0,
    100 - pinConflictCount * 25 - dmaConflictCount * 20 - warnings.length * 5
  );
  const healthGrade: PinoutAnalysisReport['healthGrade'] =
    healthScore >= 90
      ? 'excellent'
      : healthScore >= 75
        ? 'good'
        : healthScore >= 50
          ? 'warning'
          : 'critical';

  const boardSummary: BoardPinoutSummary = {
    board,
    mcu: mcuName,
    packageType: packageSpec?.displayName,
    packageKind: packageSpec?.kind,
    totalPackagePins: packageSpec?.nominalPinCount,
    gpioPackagePins: packageSpec?.gpioCount,
    typicalInterfaces: boardMeta.typicalInterfaces,
    enabledPeripheralCount: peripherals.length,
    disabledPeripheralCount,
    categoryCounts,
    usedPinCount: pinsByPhysical.size,
    usedDmaCount: allDmas.length,
    pinConflictCount,
    dmaConflictCount,
  };

  // 按引脚名称（PA0..PK15）排序输出
  allPins.sort((a, b) => a.port.localeCompare(b.port) || a.pinNumber - b.pinNumber || a.line - b.line);
  allDmas.sort((a, b) => a.controller.localeCompare(b.controller) || a.stream - b.stream || a.line - b.line);

  return {
    board,
    packageSpec,
    peripherals,
    pins: allPins,
    dmas: allDmas,
    conflicts,
    boardSummary,
    healthScore,
    healthGrade,
    warnings,
  };
}
