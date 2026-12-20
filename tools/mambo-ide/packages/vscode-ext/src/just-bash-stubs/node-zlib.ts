// SPDX-License-Identifier: Apache-2.0
/**
 * 浏览器端 `node:zlib` 精简占位符。
 * just-bash 的 browser bundle 仅在 gzip/gunzip/zcat 命令中引用 node:zlib；
 * 其余 60+ POSIX 命令与管道/重定向在浏览器端均无需 node:zlib。
 */

export const constants: Record<string, number> = {
  Z_NO_COMPRESSION: 0,
  Z_BEST_SPEED: 1,
  Z_BEST_COMPRESSION: 9,
  Z_DEFAULT_COMPRESSION: -1,
};

function unsupported(fn: string): never {
  throw new Error(`${fn} 在浏览器沙盒环境中不可用（缺少原生 node:zlib）。`);
}

export function gzipSync(): never {
  return unsupported('gzip');
}

export function gunzipSync(): never {
  return unsupported('gunzip');
}

export default {
  constants,
  gzipSync,
  gunzipSync,
};
