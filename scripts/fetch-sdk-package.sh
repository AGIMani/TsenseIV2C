#!/usr/bin/env bash
# Print only the verified archive path on stdout. Keep diagnostics on stderr.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
case "${1:-}" in
  manus)
    file=manus-runtime-3.1.1-linux-x86_64.zip
    sha=f30a18099826e1b4286b190c92a507b7173193ce84ebd749128e15b3601564e9 ;;
  *) echo "Usage: bash $0 manus" >&2; exit 2 ;;
esac
dir="$root/vendor/sdk-packages"
archive="$dir/$file"
if [[ -n ${HAND_SDK_PACKAGE_DIR:-} && -f "$HAND_SDK_PACKAGE_DIR/$file" ]]; then
  archive="$HAND_SDK_PACKAGE_DIR/$file"
fi
verify() {
  printf '%s  %s\n' "$sha" "$1" | sha256sum --check --status -
}
if [[ ! -f "$archive" ]]; then
  mkdir -p "$dir"
  work=$(mktemp -d "$dir/.fetch.XXXXXXXX")
  trap 'rm -rf -- "$work"' EXIT
  echo "Downloading $file ..." >&2
  # Fetch just this blob from the commit containing the Manus release archive.
  revision=ec34caaef09893650c707ec73fcd20b2cf087c52
  git -C "$work" init --quiet
  git -C "$work" remote add origin https://github.com/AGIMani/TsenseIV2C.git
  git -C "$work" config remote.origin.promisor true
  git -C "$work" config remote.origin.partialclonefilter blob:none
  git -C "$work" fetch --quiet --no-tags --depth=1 --filter=blob:none origin "$revision"
  git -C "$work" show "$revision:vendor/sdk-packages/$file" > "$work/$file"
  verify "$work/$file" || { echo "Downloaded SDK checksum mismatch: $file" >&2; exit 1; }
  mv -T "$work/$file" "$archive"
fi
verify "$archive" || { echo "SDK checksum mismatch: $archive" >&2; exit 1; }
printf '%s\n' "$archive"
