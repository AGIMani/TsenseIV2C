#!/usr/bin/env bash
# Install the publisher's pinned Linux SDK without a compiler or a Python environment.
set -euo pipefail
if [[ $# -gt 1 || "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo "Usage: bash $0 [--check | upstream-sdk-directory]" >&2
  if [[ $# -gt 1 ]]; then exit 2; else exit 0; fi
fi
if [[ $(uname -s) != Linux || $(uname -m) != x86_64 ]]; then
  echo 'TsenseIRetarget 1.2.0 requires Linux x86_64.' >&2
  exit 1
fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
upstream=https://github.com/AGIMani/TsenseIRetarget.git
# Pin codex/sdk-binary to a verified build.
revision=335de1b925210b9859addf6f392eab6174a2ac79
manifest_hash=8016c9f0078b4f620f3a6c54ce82bf211736f18af9022036822e36dd4f7f0e15
main_370ad3f_hash=c43c71aaa567bdb14052944280d79b5c1319270949aa3e5681c453429fdf316c
# Upstream changed its solver without changing the 1.2.0 soname.
previous_manifest_hash=6682316022ace9ff20635b7f4667b8a88a0ee225da6ee6bcc37fe0c0129e78f3
initial_120_manifest_hash=1afac6ef722e76a9c85571ea9dafb2055c234ba8c2bd0f8f71ddbc6d8599cc59
legacy_manifest_hash=6e5ed0668e1ce47931e3d01ce025ec073aac916290eee61a37304eb59a54e713
destination="$root/vendor/tsensei-retarget"

verify() (
  cd -- "$1" &&
    printf '%s  SHA256SUMS\n' "${2:-$manifest_hash}" | sha256sum --check --status - &&
    sha256sum --check --quiet SHA256SUMS &&
    [[ $(readlink lib/libtsensei_retarget.so) == libtsensei_retarget.so.1 &&
       $(readlink lib/libtsensei_retarget.so.1) == "libtsensei_retarget.so.${3:-1.2.0}" ]]
)

if [[ ${1:-} == --check ]]; then
  if [[ ! -d "$destination" ]] || ! verify "$destination"; then
    echo 'Missing or outdated TsenseIRetarget SDK. Run bash migration/ubuntu/install-retarget-sdk.sh' >&2
    exit 1
  fi
  exit 0
fi

mkdir -p -- "$root/vendor"
exec 9<"$root/vendor"
flock 9
if [[ -e "$destination" || -L "$destination" ]]; then
  if verify "$destination"; then
    echo "TsenseIRetarget 1.2.0 (${revision:0:7}) verified: $destination"
    exit 0
  fi
  if [[ -L "$destination" ]] || {
    ! verify "$destination" "$main_370ad3f_hash" &&
    ! verify "$destination" "$previous_manifest_hash" &&
    ! verify "$destination" "$initial_120_manifest_hash" &&
    ! verify "$destination" "$legacy_manifest_hash" 1.1.0
  }; then
    echo "SDK verification failed. Existing installation left unchanged: $destination" >&2
    exit 1
  fi
fi
work=$(mktemp -d "$root/vendor/.retarget-install.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
mkdir "$work/sdk"
if [[ $# -eq 1 ]]; then
  # Accept either the publisher's unpacked archive or its Git checkout.
  source_dir=$(cd -- "$1" && pwd -P)
  cp -a -- "$source_dir"/{include,lib,licenses,README.md,SHA256SUMS} "$work/sdk/"
else
  git -C "$work" init --quiet
  git -C "$work" fetch --quiet --no-tags --depth=1 "$upstream" "$revision"
  git -C "$work" archive "$revision" | tar -xf - -C "$work/sdk"
fi
verify "$work/sdk"
if [[ -d "$destination" ]]; then
  # Upgrade a verified installation without deleting untracked user files.
  backup=$(mktemp -d "$root/vendor/.retarget-install.previous.XXXXXXXX")
  mv -T -- "$destination" "$backup/sdk"
  if ! mv -T -- "$work/sdk" "$destination"; then
    mv -T -- "$backup/sdk" "$destination"
    exit 1
  fi
  echo "Previous SDK moved to $backup/sdk"
else
  mv -T -- "$work/sdk" "$destination"
fi
echo "TsenseIRetarget 1.2.0 (${revision:0:7}) installed: $destination"
