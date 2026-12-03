#!/usr/bin/env bash
# Install the publisher's pinned Linux SDK without a compiler or a Python environment.
set -euo pipefail
if [[ $# -gt 1 || "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo "Usage: bash $0 [upstream-sdk-directory]" >&2
  if [[ $# -gt 1 ]]; then exit 2; else exit 0; fi
fi
if [[ $(uname -s) != Linux || $(uname -m) != x86_64 ]]; then
  echo 'TsenseIRetarget 1.1.0 requires Linux x86_64.' >&2
  exit 1
fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
upstream=https://github.com/AGIMani/TsenseIRetarget.git
revision=b3d4b8f394d6580776e361970c46c4ee7fccfe14
manifest_hash=368c0b3d90afc5a540acd5db29e39162b4d174f7e7d19c5235c517963e317393
destination="$root/vendor/tsensei-retarget"

verify() (
  cd -- "$1" &&
    printf '%s  SHA256SUMS\n' "$manifest_hash" | sha256sum --check --status - &&
    sha256sum --check --quiet SHA256SUMS &&
    [[ $(readlink lib/libtsensei_retarget.so) == libtsensei_retarget.so.1 &&
       $(readlink lib/libtsensei_retarget.so.1) == libtsensei_retarget.so.1.1.0 ]]
)

mkdir -p -- "$root/vendor"
exec 9<"$root/vendor"
flock 9
if [[ -e "$destination" || -L "$destination" ]]; then
  if verify "$destination"; then
    echo "TsenseIRetarget 1.1.0 verified: $destination"
    exit 0
  fi
  echo "SDK verification failed. Move $destination aside, then rerun the installer." >&2
  exit 1
fi
work=$(mktemp -d "$root/vendor/.retarget-install.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
mkdir "$work/sdk"
if [[ $# -eq 1 ]]; then
  # Accept either the publisher's unpacked archive or its Git checkout.
  source_dir=$(cd -- "$1" && pwd -P)
  cp -a -- "$source_dir"/{bin,examples,include,lib,licenses,models,validation,README.zh-CN.md,SHA256SUMS} "$work/sdk/"
else
  git -C "$work" init --quiet
  git -C "$work" fetch --quiet --no-tags --depth=1 "$upstream" "$revision"
  git -C "$work" archive "$revision" | tar -xf - -C "$work/sdk"
fi
verify "$work/sdk"
mv -T -- "$work/sdk" "$destination"
echo "TsenseIRetarget 1.1.0 installed: $destination"
