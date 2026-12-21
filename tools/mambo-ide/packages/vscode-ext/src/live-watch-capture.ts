// SPDX-License-Identifier: Apache-2.0

/** Host receive times, in chronological order even after the buffer wraps. */
export class WatchCapture {
  private readonly times = new Float64Array(4096);
  private readonly values = new Float64Array(4096);
  count = 0;

  append(time: number, value: number): void {
    const index = this.count++ % this.times.length;
    this.times[index] = time;
    this.values[index] = value;
  }

  *points(from = 0): IterableIterator<[number, number]> {
    for (let n = Math.max(from, this.count - this.times.length); n < this.count; n++) {
      const i = n % this.times.length;
      yield [this.times[i], this.values[i]];
    }
  }

  // Keep extrema, in acquisition order, over the last two seconds.
  trend(): number[] {
    if (!this.count) return [];
    const start = this.times[(this.count - 1) % this.times.length] - 2000;
    const bins: { min: number; max: number; low: number; high: number }[] = [];
    for (let i = this.count - 1; i >= Math.max(0, this.count - this.times.length); i--) {
      const index = i % this.times.length;
      const dt = this.times[index] - start;
      if (dt < 0) break;
      const bin = Math.floor(dt / 64);
      const v = this.values[index];
      const b = bins[bin] ??= { min: v, max: v, low: i, high: i };
      if (v < b.min) { b.min = v; b.low = i; }
      if (v > b.max) { b.max = v; b.high = i; }
    }
    return bins.flatMap(b => b.low === b.high ? [b.min] :
      b.low < b.high ? [b.min, b.max] : [b.max, b.min]);
  }
}
