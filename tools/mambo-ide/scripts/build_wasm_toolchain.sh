#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Reproducible CI builder for llvm-arm.wasm (Clang + LLD unified LLVM driver)
# compiled from authoritative upstream sources only:
#   - WebAssembly/wasi-sdk release wasi-sdk-29
#   - YoWASP/llvm-project pinned commit 97196c8eeb1d495fa43bb8af2fb26af5ef5b89fb
#
# Outputs under OUT_DIR:
#   - llvm-arm.wasm.gz
#   - clang-res-bundle.json.gz
#   - SHA256SUMS.txt

set -euo pipefail

readonly WASI_SDK_VERSION="${WASI_SDK_VERSION:-29.0}"
readonly WASI_SDK_TAG="${WASI_SDK_TAG:-wasi-sdk-29}"
readonly WASI_SDK_REPO="${WASI_SDK_REPO:-WebAssembly/wasi-sdk}"
readonly WASI_SDK_SHA256="${WASI_SDK_SHA256:-}"
readonly ALLOW_UNVERIFIED_WASI_SDK="${ALLOW_UNVERIFIED_WASI_SDK:-0}"

readonly LLVM_REPO_SLUG="${LLVM_REPO_SLUG:-YoWASP/llvm-project}"
readonly LLVM_COMMIT="${LLVM_COMMIT:-97196c8eeb1d495fa43bb8af2fb26af5ef5b89fb}"
readonly LLVM_TARBALL_SHA256="${LLVM_TARBALL_SHA256:-}"

readonly WORK_DIR="${WORK_DIR:-$(pwd)/.wasm-build}"
readonly OUT_DIR="${OUT_DIR:-$(pwd)/.wasm-out}"
readonly KEEP_UNCOMPRESSED="${KEEP_UNCOMPRESSED:-0}"

log() {
  printf '[build_wasm_toolchain] %s\n' "$*" >&2
}

die() {
  printf '[build_wasm_toolchain] ERROR: %s\n' "$*" >&2
  exit 1
}

require_cmd() {
  command -v "$1" >/dev/null 2>&1 || die "Missing required command: $1"
}

detect_jobs() {
  if [[ -n "${JOBS:-}" ]]; then
    printf '%s\n' "${JOBS}"
  elif command -v nproc >/dev/null 2>&1; then
    nproc
  elif command -v sysctl >/dev/null 2>&1; then
    sysctl -n hw.ncpu
  else
    printf '4\n'
  fi
}

detect_wasi_sdk_platform() {
  local os arch
  os="$(uname -s)"
  arch="$(uname -m)"
  case "${os}:${arch}" in
    Linux:x86_64)
      printf 'x86_64-linux\n'
      ;;
    Linux:aarch64 | Linux:arm64)
      printf 'arm64-linux\n'
      ;;
    Darwin:x86_64)
      printf 'x86_64-macos\n'
      ;;
    Darwin:arm64)
      printf 'arm64-macos\n'
      ;;
    *)
      die "Unsupported host platform for wasi-sdk: ${os}/${arch}"
      ;;
  esac
}

sha256_file() {
  local file="$1"
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "${file}" | awk '{print $1}'
  elif command -v shasum >/dev/null 2>&1; then
    shasum -a 256 "${file}" | awk '{print $1}'
  else
    die "Missing sha256sum or shasum"
  fi
}

verify_sha256() {
  local file="$1"
  local expected="$2"
  local label="$3"
  local actual

  if [[ ! "${expected}" =~ ^[0-9a-fA-F]{64}$ ]]; then
    die "Invalid SHA-256 digest for ${label}: ${expected}"
  fi

  actual="$(sha256_file "${file}")"
  if [[ "${actual,,}" != "${expected,,}" ]]; then
    die "SHA-256 mismatch for ${label}: expected ${expected}, got ${actual}"
  fi
  log "Verified SHA-256 for ${label}: ${actual}"
}

fetch_wasi_sdk_digest_from_api() {
  local asset_name="$1"
  local api_url="https://api.github.com/repos/${WASI_SDK_REPO}/releases/tags/${WASI_SDK_TAG}"
  local auth_args=()
  local json_payload digest

  if [[ -n "${GITHUB_TOKEN:-}" ]]; then
    auth_args=(-H "Authorization: Bearer ${GITHUB_TOKEN}")
  fi

  json_payload="$(curl -fsSL \
    -H "Accept: application/vnd.github+json" \
    "${auth_args[@]}" \
    "${api_url}")" || return 1

  digest="$(printf '%s' "${json_payload}" | python3 -c '
import json, sys
target = sys.argv[1]
data = json.load(sys.stdin)
for asset in data.get("assets", []):
    if asset.get("name") == target:
        raw = asset.get("digest") or ""
        if raw.startswith("sha256:"):
            print(raw.split(":", 1)[1].strip())
        elif raw:
            print(raw.strip())
        break
' "${asset_name}")" || return 1

  printf '%s\n' "${digest}"
}

download_and_verify_wasi_sdk() {
  local platform asset_name url archive_path extract_dir expected_digest

  platform="$(detect_wasi_sdk_platform)"
  asset_name="wasi-sdk-${WASI_SDK_VERSION}-${platform}.tar.gz"
  url="https://github.com/${WASI_SDK_REPO}/releases/download/${WASI_SDK_TAG}/${asset_name}"
  archive_path="${WORK_DIR}/${asset_name}"
  extract_dir="${WORK_DIR}/wasi-sdk-${WASI_SDK_VERSION}-${platform}"

  if [[ ! -f "${archive_path}" ]]; then
    log "Downloading ${url}"
    curl -fsSL --retry 3 --retry-delay 2 -o "${archive_path}" "${url}"
  else
    log "Reusing cached archive ${archive_path}"
  fi

  expected_digest="${WASI_SDK_SHA256}"
  if [[ -z "${expected_digest}" ]]; then
    log "Fetching official SHA-256 digest for ${asset_name} from GitHub Releases API"
    expected_digest="$(fetch_wasi_sdk_digest_from_api "${asset_name}" || true)"
  fi

  if [[ -n "${expected_digest}" ]]; then
    verify_sha256 "${archive_path}" "${expected_digest}" "${asset_name}"
  elif [[ "${ALLOW_UNVERIFIED_WASI_SDK}" == "1" ]]; then
    log "WARNING: No digest returned by API; continuing due to ALLOW_UNVERIFIED_WASI_SDK=1"
  else
    die "Unable to verify SHA-256 for ${asset_name}. Set WASI_SDK_SHA256 explicitly."
  fi

  if [[ ! -d "${extract_dir}" ]]; then
    log "Extracting ${asset_name}"
    tar -xzf "${archive_path}" -C "${WORK_DIR}"
  fi

  printf '%s\n' "${extract_dir}"
}

download_and_extract_llvm() {
  local archive_path="${WORK_DIR}/llvm-project-${LLVM_COMMIT}.tar.gz"
  local url="https://github.com/${LLVM_REPO_SLUG}/archive/${LLVM_COMMIT}.tar.gz"
  local src_dir="${WORK_DIR}/llvm-project-${LLVM_COMMIT}"

  if [[ ! -f "${archive_path}" ]]; then
    log "Downloading ${url}"
    curl -fsSL --retry 3 --retry-delay 2 -o "${archive_path}" "${url}"
  else
    log "Reusing cached LLVM archive ${archive_path}"
  fi

  if [[ -n "${LLVM_TARBALL_SHA256}" ]]; then
    verify_sha256 "${archive_path}" "${LLVM_TARBALL_SHA256}" "llvm-project-${LLVM_COMMIT}.tar.gz"
  fi

  if [[ ! -d "${src_dir}/llvm" ]]; then
    log "Extracting LLVM sources (${LLVM_COMMIT})"
    tar -xzf "${archive_path}" -C "${WORK_DIR}"
  fi

  [[ -d "${src_dir}/llvm" ]] || die "Expected LLVM source directory not found: ${src_dir}/llvm"
  printf '%s\n' "${src_dir}"
}

build_host_tablegen() {
  local src_dir="$1"
  local host_build="$2"
  local jobs="$3"
  local extra_args=()

  if command -v clang >/dev/null 2>&1 && command -v clang++ >/dev/null 2>&1; then
    extra_args+=(-DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++)
    if command -v ld.lld >/dev/null 2>&1; then
      extra_args+=(-DLLVM_USE_LINKER=lld)
    fi
  fi
  if [[ "${USE_CCACHE:-1}" != "0" ]] && command -v ccache >/dev/null 2>&1; then
    extra_args+=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
  fi

  log "Configuring host TableGen build"
  cmake -G Ninja \
    -S "${src_dir}/llvm" \
    -B "${host_build}" \
    -DCMAKE_BUILD_TYPE=Release \
    "${extra_args[@]}" \
    -DLLVM_ENABLE_PROJECTS="clang;lld" \
    -DLLVM_TARGETS_TO_BUILD="ARM" \
    -DLLVM_INCLUDE_TESTS=OFF \
    -DLLVM_INCLUDE_EXAMPLES=OFF \
    -DLLVM_INCLUDE_BENCHMARKS=OFF \
    -DLLVM_ENABLE_TERMINFO=OFF \
    -DLLVM_ENABLE_ZLIB=OFF \
    -DLLVM_ENABLE_ZSTD=OFF \
    -DLLVM_ENABLE_LIBXML2=OFF

  log "Building host llvm-tblgen and clang-tblgen"
  cmake --build "${host_build}" --target llvm-tblgen clang-tblgen -- -j"${jobs}"
}

build_wasm_llvm_driver() {
  local src_dir="$1"
  local wasi_sdk_dir="$2"
  local host_build="$3"
  local wasm_build="$4"
  local wasm_install="$5"
  local jobs="$6"

  local opt_flags="--sysroot ${wasi_sdk_dir}/share/wasi-sysroot -mcpu=lime1 -D_WASI_EMULATED_MMAN -Os -ffunction-sections -fdata-sections"
  local link_flags="--sysroot ${wasi_sdk_dir}/share/wasi-sysroot -lwasi-emulated-mman -Wl,--max-memory=4294967296 -Wl,-z,stack-size=8388608,--stack-first -Wl,--gc-sections -Wl,--strip-all"
  local toolchain_file="${WORK_DIR}/Toolchain-WASI-LLVM.cmake"
  local ar_bin="${wasi_sdk_dir}/bin/llvm-ar"
  local ranlib_bin="${wasi_sdk_dir}/bin/llvm-ranlib"

  [[ -x "${ar_bin}" ]] || ar_bin="${wasi_sdk_dir}/bin/ar"
  [[ -x "${ranlib_bin}" ]] || ranlib_bin="${wasi_sdk_dir}/bin/ranlib"
  [[ -d "${wasi_sdk_dir}/share/wasi-sysroot" ]] || die "Missing WASI sysroot: ${wasi_sdk_dir}/share/wasi-sysroot"

  cat > "${toolchain_file}" <<EOF
set(CMAKE_SYSTEM_NAME WASI)
set(CMAKE_SYSTEM_VERSION 1)
set(CMAKE_SYSTEM_PROCESSOR wasm32)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
set(CMAKE_C_COMPILER "${wasi_sdk_dir}/bin/clang")
set(CMAKE_C_COMPILER_TARGET wasm32-wasip1)
set(CMAKE_CXX_COMPILER "${wasi_sdk_dir}/bin/clang++")
set(CMAKE_CXX_COMPILER_TARGET wasm32-wasip1)
set(CMAKE_LINKER "${wasi_sdk_dir}/bin/wasm-ld")
set(CMAKE_AR "${ar_bin}")
set(CMAKE_RANLIB "${ranlib_bin}")
set(CMAKE_C_FLAGS "${opt_flags}")
set(CMAKE_CXX_FLAGS "${opt_flags}")
set(CMAKE_EXE_LINKER_FLAGS "${link_flags}")
EOF

  local wasm_extra_args=()
  if [[ "${USE_CCACHE:-1}" != "0" ]] && command -v ccache >/dev/null 2>&1; then
    wasm_extra_args+=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
  fi

  log "Configuring WASI cross-build for llvm-arm.wasm (non-LTO, unified llvm-driver, emulated mman)"
  cmake -G Ninja \
    -S "${src_dir}/llvm" \
    -B "${wasm_build}" \
    -DCMAKE_TOOLCHAIN_FILE="${toolchain_file}" \
    -DCMAKE_BUILD_TYPE=MinSizeRel \
    -DCMAKE_INSTALL_PREFIX="${wasm_install}" \
    "${wasm_extra_args[@]}" \
    -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF \
    -DLLVM_TABLEGEN="${host_build}/bin/llvm-tblgen" \
    -DCLANG_TABLEGEN="${host_build}/bin/clang-tblgen" \
    -DLLVM_TARGETS_TO_BUILD="ARM" \
    -DLLVM_DEFAULT_TARGET_TRIPLE="thumbv7em-none-eabihf" \
    -DLLVM_ENABLE_PROJECTS="clang;lld" \
    -DLLVM_TOOL_LLVM_DRIVER_BUILD=ON \
    -DLLVM_TOOL_LLVM_AR_BUILD=ON \
    -DLLVM_TOOL_LLVM_NM_BUILD=ON \
    -DLLVM_TOOL_LLVM_OBJCOPY_BUILD=ON \
    -DLLVM_TOOL_LLVM_OBJDUMP_BUILD=ON \
    -DLLVM_TOOL_LLVM_READOBJ_BUILD=ON \
    -DLLVM_TOOL_LLVM_SIZE_BUILD=ON \
    -DLLVM_TOOL_LLVM_SYMBOLIZER_BUILD=ON \
    -DLLVM_TOOL_LLVM_CXXFILT_BUILD=ON \
    -DLLVM_ENABLE_THREADS=OFF \
    -DLLVM_ENABLE_PIC=OFF \
    -DLLVM_ENABLE_LTO=OFF \
    -DLLVM_ENABLE_TERMINFO=OFF \
    -DLLVM_ENABLE_ZLIB=OFF \
    -DLLVM_ENABLE_ZSTD=OFF \
    -DLLVM_ENABLE_LIBXML2=OFF \
    -DLLVM_ENABLE_LIBEDIT=OFF \
    -DLLVM_ENABLE_BINDINGS=OFF \
    -DLLVM_INCLUDE_TESTS=OFF \
    -DLLVM_INCLUDE_EXAMPLES=OFF \
    -DLLVM_INCLUDE_BENCHMARKS=OFF \
    -DLLVM_INCLUDE_DOCS=OFF \
    -DLLVM_INCLUDE_UTILS=OFF \
    -DLLVM_ENABLE_UNWIND_TABLES=OFF \
    -DCLANG_ENABLE_STATIC_ANALYZER=OFF \
    -DCLANG_INCLUDE_TESTS=OFF \
    -DCLANG_INCLUDE_DOCS=OFF \
    -DCLANG_BUILD_TOOLS=OFF \
    -DLLD_BUILD_TOOLS=OFF \
    -DLLVM_BUILD_TOOLS=OFF \
    -DCLANG_TOOL_DRIVER_BUILD=ON \
    -DCLANG_TOOL_CLANG_INSTALLAPI_BUILD=OFF \
    -DCLANG_TOOL_CLANG_SCAN_DEPS_BUILD=OFF \
    -DLLVM_TOOL_LLVM_GSYMUTIL_BUILD=OFF \
    -DLLVM_TOOL_DSYMUTIL_BUILD=OFF \
    -DLLVM_TOOL_LLVM_CGDATA_BUILD=OFF \
    -DLLVM_TOOL_LLVM_DEBUGINFOD_BUILD=OFF \
    -DLLVM_TOOL_LLVM_DEBUGINFOD_FIND_BUILD=OFF \
    -DLLVM_TOOL_LLVM_DWARFDUMP_BUILD=OFF \
    -DLLVM_TOOL_LLVM_DWP_BUILD=OFF \
    -DLLVM_TOOL_LLVM_IFS_BUILD=OFF \
    -DLLVM_TOOL_LLVM_LIBTOOL_DARWIN_BUILD=OFF \
    -DLLVM_TOOL_LLVM_LIPO_BUILD=OFF \
    -DLLVM_TOOL_LLVM_ML_BUILD=OFF \
    -DLLVM_TOOL_LLVM_RC_BUILD=OFF \
    -DLLVM_TOOL_SANCOV_BUILD=OFF \
    -DLLVM_BUILD_STATIC=ON \
    -DUNIX=1

  log "Building unified llvm driver and clang resource headers for WASI"
  cmake --build "${wasm_build}" --target llvm clang-resource-headers -- -j"${jobs}"

  if [[ "${USE_CCACHE:-1}" != "0" ]] && command -v ccache >/dev/null 2>&1; then
    log "ccache statistics:"
    ccache -s >&2 || true
  fi

  log "Installing Clang resource headers"
  cmake --install "${wasm_build}" --component clang-resource-headers
}

package_artifacts() {
  local wasm_build="$1"
  local wasm_install="$2"
  local wasm_bin="${wasm_build}/bin/llvm"
  local out_wasm="${OUT_DIR}/llvm-arm.wasm"
  local out_wasm_gz="${OUT_DIR}/llvm-arm.wasm.gz"
  local out_res_gz="${OUT_DIR}/clang-res-bundle.json.gz"
  local checksums_file="${OUT_DIR}/SHA256SUMS.txt"

  if [[ ! -f "${wasm_bin}" && -f "${wasm_build}/bin/llvm.wasm" ]]; then
    wasm_bin="${wasm_build}/bin/llvm.wasm"
  fi
  [[ -f "${wasm_bin}" ]] || die "Built unified llvm driver binary not found in ${wasm_build}/bin"

  mkdir -p "${OUT_DIR}"
  cp -f "${wasm_bin}" "${out_wasm}"

  log "Compressing llvm-arm.wasm -> llvm-arm.wasm.gz"
  gzip -9 -n -c "${out_wasm}" > "${out_wasm_gz}"

  log "Bundling Clang resource headers -> clang-res-bundle.json.gz"
  python3 - "${wasm_install}" "${wasm_build}" "${LLVM_COMMIT}" "${out_res_gz}" <<'PY'
import gzip
import json
import os
import pathlib
import sys

install_dir = pathlib.Path(sys.argv[1])
build_dir = pathlib.Path(sys.argv[2])
llvm_commit = sys.argv[3]
out_path = pathlib.Path(sys.argv[4])

candidates = sorted((install_dir / "lib" / "clang").glob("*"))
if not candidates:
    candidates = sorted((build_dir / "lib" / "clang").glob("*"))
if not candidates:
    raise SystemExit("Unable to locate clang resource directory (lib/clang/*)")

res_dir = candidates[-1]
include_root = res_dir / "include"
if not include_root.is_dir():
    raise SystemExit(f"Missing clang include directory: {include_root}")

files = {}
for path in sorted(include_root.rglob("*")):
    if not path.is_file():
        continue
    rel = path.relative_to(res_dir).as_posix()
    files[rel] = path.read_text(encoding="utf-8", errors="replace")

bundle = {
    "schemaVersion": 1,
    "llvmCommit": llvm_commit,
    "resourceVersion": res_dir.name,
    "resourceDir": f"/clang/{res_dir.name}",
    "fileCount": len(files),
    "files": files,
}

payload = json.dumps(bundle, ensure_ascii=False, separators=(",", ":"), sort_keys=True).encode("utf-8")
with out_path.open("wb") as fh:
    with gzip.GzipFile(filename="", mode="wb", fileobj=fh, compresslevel=9, mtime=0) as gz:
        gz.write(payload)
print(f"[build_wasm_toolchain] Packaged {len(files)} clang headers into {out_path}")
PY

  if [[ "${KEEP_UNCOMPRESSED}" != "1" ]]; then
    rm -f "${out_wasm}"
  fi

  log "Writing SHA256SUMS.txt"
  (
    cd "${OUT_DIR}"
    local files_to_hash=("llvm-arm.wasm.gz" "clang-res-bundle.json.gz")
    if [[ -f "llvm-arm.wasm" ]]; then
      files_to_hash+=("llvm-arm.wasm")
    fi
    if command -v sha256sum >/dev/null 2>&1; then
      sha256sum "${files_to_hash[@]}" > "${checksums_file}"
    else
      shasum -a 256 "${files_to_hash[@]}" > "${checksums_file}"
    fi
  )

  log "Artifacts generated in ${OUT_DIR}:"
  ls -lh "${OUT_DIR}"
}

main() {
  local jobs wasi_sdk_dir src_dir host_build wasm_build wasm_install

  require_cmd cmake
  require_cmd ninja
  require_cmd curl
  require_cmd tar
  require_cmd gzip
  require_cmd python3

  mkdir -p "${WORK_DIR}" "${OUT_DIR}"
  jobs="$(detect_jobs)"
  log "Using ${jobs} parallel build jobs"
  log "Source commit: ${LLVM_REPO_SLUG}@${LLVM_COMMIT}"
  log "WASI SDK: ${WASI_SDK_REPO}@${WASI_SDK_TAG} (${WASI_SDK_VERSION})"

  wasi_sdk_dir="$(download_and_verify_wasi_sdk)"
  src_dir="$(download_and_extract_llvm)"

  host_build="${WORK_DIR}/build-host-tblgen"
  wasm_build="${WORK_DIR}/build-wasm-llvm"
  wasm_install="${WORK_DIR}/install-wasm-llvm"

  build_host_tablegen "${src_dir}" "${host_build}" "${jobs}"
  build_wasm_llvm_driver "${src_dir}" "${wasi_sdk_dir}" "${host_build}" "${wasm_build}" "${wasm_install}" "${jobs}"
  package_artifacts "${wasm_build}" "${wasm_install}"
}

main "$@"
