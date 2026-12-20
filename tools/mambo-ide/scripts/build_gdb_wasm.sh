#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Reproducible CI builder for arm-none-eabi-gdb WebAssembly assets compiled from
# authoritative upstream GNU binutils-gdb sources via pinned commit of:
#   https://github.com/carlosperate/arm-none-eabi-gdb-wasm
#
# Usage:
#   bash tools/mambo-ide/scripts/build_gdb_wasm.sh [--out-dir <dir>] [--work-dir <dir>] [--ref <sha>]
#
# Outputs under OUT_DIR (default: ./out-gdb-wasm):
#   - gdb.wasm.gz          (gzip -9 compressed WebAssembly module, ~2.3 MB)
#   - gdb.js               (Emscripten JS loader glue, ~97 KB)
#   - gdb-licenses.tar.gz  (GPLv3 and upstream third-party license bundle)
#   - gdb-manifest.json    (SHA-256 checksums, sizes, upstream commit SHA, GPLv3 notice)

set -euo pipefail

readonly GDB_WASM_REPO_SLUG="${GDB_WASM_REPO_SLUG:-carlosperate/arm-none-eabi-gdb-wasm}"
readonly GDB_WASM_REPO_URL="${GDB_WASM_REPO_URL:-https://github.com/${GDB_WASM_REPO_SLUG}.git}"
GDB_WASM_REF="${GDB_WASM_REF:-89b6b4a0384ebeeb6b0e94a982cd930357d78a13}"
OUT_DIR="${OUT_DIR:-./out-gdb-wasm}"
WORK_DIR="${WORK_DIR:-}"
DOCKER_IMAGE="${DOCKER_IMAGE:-}"
readonly MAX_STATIC_ASSET_BYTES=$((25 * 1024 * 1024))

CREATED_TEMP_WORK_DIR=0

log() {
  printf '[build_gdb_wasm] %s\n' "$*" >&2
}

die() {
  printf '[build_gdb_wasm] ERROR: %s\n' "$*" >&2
  exit 1
}

usage() {
  cat <<'EOF'
Usage: build_gdb_wasm.sh [options]

Options:
  --out-dir <dir>   Output directory for packaged artifacts (default: ./out-gdb-wasm)
  --work-dir <dir>  Working directory for upstream git checkout (default: mktemp -d)
  --ref <sha>       Override pinned upstream commit SHA (default: $GDB_WASM_REF)
  -h, --help        Show this help message
EOF
}

require_cmd() {
  command -v "$1" >/dev/null 2>&1 || die "Missing required command: $1"
}

resolve_abs_path() {
  python3 -c 'import os, sys; print(os.path.abspath(sys.argv[1]))' "$1"
}

cleanup() {
  if [[ "${CREATED_TEMP_WORK_DIR}" == "1" && -n "${WORK_DIR}" && -d "${WORK_DIR}" ]]; then
    rm -rf "${WORK_DIR}" 2>/dev/null || true
  fi
}

parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --out-dir)
        [[ $# -ge 2 ]] || die "Missing value for --out-dir"
        OUT_DIR="$2"
        shift 2
        ;;
      --out-dir=*)
        OUT_DIR="${1#*=}"
        shift
        ;;
      --work-dir)
        [[ $# -ge 2 ]] || die "Missing value for --work-dir"
        WORK_DIR="$2"
        shift 2
        ;;
      --work-dir=*)
        WORK_DIR="${1#*=}"
        shift
        ;;
      --ref)
        [[ $# -ge 2 ]] || die "Missing value for --ref"
        GDB_WASM_REF="$2"
        shift 2
        ;;
      --ref=*)
        GDB_WASM_REF="${1#*=}"
        shift
        ;;
      -h | --help)
        usage
        exit 0
        ;;
      *)
        die "Unknown argument: $1"
        ;;
    esac
  done
}

verify_wasm_magic() {
  local wasm_path="$1"
  python3 - "${wasm_path}" <<'PY'
import pathlib, sys

wasm_path = pathlib.Path(sys.argv[1])
if not wasm_path.is_file():
    raise SystemExit(f"Missing WebAssembly file: {wasm_path}")
data = wasm_path.read_bytes()
if len(data) < 8:
    raise SystemExit(f"WebAssembly file is truncated ({len(data)} bytes): {wasm_path}")
magic = data[:4]
if magic != b"\x00asm":
    raise SystemExit(f"Invalid WebAssembly magic bytes in {wasm_path}: {magic!r} (expected b'\\x00asm')")
PY
}

checkout_upstream() {
  local src_dir="$1"

  if [[ ! -d "${src_dir}/.git" ]]; then
    log "Cloning ${GDB_WASM_REPO_URL} (with submodules) into ${src_dir}"
    git clone --recurse-submodules "${GDB_WASM_REPO_URL}" "${src_dir}"
  else
    log "Reusing existing upstream checkout in ${src_dir}"
  fi

  if ! git -C "${src_dir}" cat-file -e "${GDB_WASM_REF}^{commit}" 2>/dev/null; then
    log "Fetching commit ${GDB_WASM_REF} from origin"
    git -C "${src_dir}" fetch --tags origin "${GDB_WASM_REF}" || git -C "${src_dir}" fetch --all --tags
  fi

  log "Checking out pinned ref ${GDB_WASM_REF}"
  git -C "${src_dir}" checkout --force "${GDB_WASM_REF}"
  git -C "${src_dir}" submodule sync --recursive
  git -C "${src_dir}" submodule update --init --recursive

  local resolved_commit
  resolved_commit="$(git -C "${src_dir}" rev-parse HEAD)"
  log "Resolved upstream commit: ${resolved_commit}"
  printf '%s\n' "${resolved_commit}"
}

build_in_docker() {
  local src_dir="$1"
  local image_tag="$2"

  [[ -f "${src_dir}/Dockerfile" ]] || die "Upstream Dockerfile not found in ${src_dir}"
  [[ -f "${src_dir}/build.sh" ]] || die "Upstream build.sh not found in ${src_dir}"

  log "Building Docker image ${image_tag} from upstream Dockerfile"
  docker build -t "${image_tag}" "${src_dir}"

  log "Running upstream /proj/build.sh inside Docker container"
  docker run --rm -v "${src_dir}:/proj" "${image_tag}" bash /proj/build.sh
}

package_outputs() {
  local src_dir="$1"
  local out_dir="$2"
  local resolved_commit="$3"

  local dist_dir="${src_dir}/dist"
  local raw_wasm="${dist_dir}/gdb.wasm"
  local raw_js="${dist_dir}/gdb.js"
  local licenses_dir="${dist_dir}/licenses"

  [[ -f "${raw_wasm}" ]] || die "Expected build output not found: ${raw_wasm}"
  [[ -f "${raw_js}" ]] || die "Expected build output not found: ${raw_js}"
  [[ -d "${licenses_dir}" ]] || die "Expected licenses directory not found: ${licenses_dir}"

  log "Validating WebAssembly magic header (\\0asm) in ${raw_wasm}"
  verify_wasm_magic "${raw_wasm}"

  mkdir -p "${out_dir}"

  log "Compressing gdb.wasm -> ${out_dir}/gdb.wasm.gz"
  gzip -9 -n -c "${raw_wasm}" > "${out_dir}/gdb.wasm.gz"

  log "Copying gdb.js -> ${out_dir}/gdb.js"
  cp -f "${raw_js}" "${out_dir}/gdb.js"

  log "Archiving upstream licenses -> ${out_dir}/gdb-licenses.tar.gz"
  tar -czf "${out_dir}/gdb-licenses.tar.gz" -C "${dist_dir}" licenses

  log "Generating ${out_dir}/gdb-manifest.json"
  python3 - "${out_dir}" "${raw_wasm}" "${GDB_WASM_REPO_SLUG}" "${GDB_WASM_REF}" "${resolved_commit}" "${MAX_STATIC_ASSET_BYTES}" <<'PY'
import datetime
import hashlib
import json
import pathlib
import sys

out_dir = pathlib.Path(sys.argv[1])
raw_wasm = pathlib.Path(sys.argv[2])
repo_slug = sys.argv[3]
pinned_ref = sys.argv[4]
resolved_commit = sys.argv[5]
max_bytes = int(sys.argv[6])


def file_meta(path: pathlib.Path) -> dict:
    data = path.read_bytes()
    if len(data) == 0:
        raise SystemExit(f"Packaged artifact is empty: {path}")
    if len(data) >= max_bytes:
        raise SystemExit(
            f"Packaged artifact exceeds static hosting limit ({len(data)} >= {max_bytes} bytes): {path}"
        )
    return {
        "size": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }


raw_wasm_bytes = raw_wasm.read_bytes()
gdb_wasm_gz_meta = file_meta(out_dir / "gdb.wasm.gz")
gdb_wasm_gz_meta["uncompressedSize"] = len(raw_wasm_bytes)
gdb_wasm_gz_meta["uncompressedSha256"] = hashlib.sha256(raw_wasm_bytes).hexdigest()

gdb_js_meta = file_meta(out_dir / "gdb.js")
gdb_licenses_meta = file_meta(out_dir / "gdb-licenses.tar.gz")

manifest = {
    "schemaVersion": 1,
    "artifact": "arm-none-eabi-gdb-wasm",
    "upstream": {
        "repository": repo_slug,
        "url": f"https://github.com/{repo_slug}",
        "pinnedRef": pinned_ref,
        "commit": resolved_commit,
    },
    "license": {
        "spdx": "GPL-3.0-or-later",
        "notice": (
            "GNU GDB (arm-none-eabi) compiled from authoritative upstream GNU binutils-gdb "
            f"source via {repo_slug}@{resolved_commit}. Full GNU GPLv3 and third-party license "
            "texts are bundled in gdb-licenses.tar.gz."
        ),
        "licensesArchive": "gdb-licenses.tar.gz",
    },
    "builtAt": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    "files": {
        "gdb.wasm.gz": gdb_wasm_gz_meta,
        "gdb.js": gdb_js_meta,
        "gdb-licenses.tar.gz": gdb_licenses_meta,
    },
}

manifest_path = out_dir / "gdb-manifest.json"
manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=False) + "\n", encoding="utf-8")
PY

  log "Packaged GDB Wasm artifacts in ${out_dir}:"
  ls -lh "${out_dir}/gdb.wasm.gz" "${out_dir}/gdb.js" "${out_dir}/gdb-licenses.tar.gz" "${out_dir}/gdb-manifest.json" >&2
}

main() {
  parse_args "$@"

  require_cmd git
  require_cmd docker
  require_cmd gzip
  require_cmd tar
  require_cmd python3

  if [[ -z "${WORK_DIR}" ]]; then
    WORK_DIR="$(mktemp -d)"
    CREATED_TEMP_WORK_DIR=1
    trap cleanup EXIT
  else
    mkdir -p "${WORK_DIR}"
  fi

  local abs_work_dir abs_out_dir src_dir resolved_commit image_tag
  abs_work_dir="$(resolve_abs_path "${WORK_DIR}")"
  abs_out_dir="$(resolve_abs_path "${OUT_DIR}")"
  src_dir="${abs_work_dir}/arm-none-eabi-gdb-wasm"

  log "Upstream source: ${GDB_WASM_REPO_SLUG}@${GDB_WASM_REF}"
  log "Output directory: ${abs_out_dir}"

  resolved_commit="$(checkout_upstream "${src_dir}")"
  image_tag="${DOCKER_IMAGE:-mambo-arm-none-eabi-gdb-wasm:${resolved_commit:0:12}}"

  build_in_docker "${src_dir}" "${image_tag}"
  package_outputs "${src_dir}" "${abs_out_dir}" "${resolved_commit}"
}

main "$@"
