#!/usr/bin/env bash
set -euo pipefail
dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$(cd -- "$dir/.." && pwd -P)

if [[ ${1:-} == --install-hooks ]]; then
  [[ -e "$root/.git" ]] || exit 0
  if git -C "$root" config --get core.hooksPath >/dev/null; then
    echo 'Custom core.hooksPath preserved. Add install-retarget-sdk.sh to your own hooks.' >&2
    exit 0
  fi
  hooks=$(git -C "$root" rev-parse --path-format=absolute --git-path hooks)
  mkdir -p "$hooks"
  for event in post-merge post-rewrite; do
    target="$hooks/$event"
    if [[ -e "$target" || -L "$target" ]]; then
      # Replace only the exact hook installed by the former Ubuntu launcher.
      if [[ -L "$target" || ! -f "$target" || $(sha256sum < "$target") != f806f68ae1293f34d99987061b5702d4f0e84a95e5303c7a537863a1bc5f2aba* ]]; then
        grep -qF 'scripts/install-retarget-sdk.sh' "$target" ||
          echo "Existing Git hook preserved: $target" >&2
        continue
      fi
    fi
    cat > "$target" <<'HOOK'
#!/bin/sh
# TsenseIV2C: update only after merge/fast-forward or rebase, never after amend.
[ "$1" != amend ] || exit 0
[ -f scripts/install-retarget-sdk.sh ] || exit 0
unset $(git rev-parse --local-env-vars)
bash scripts/install-retarget-sdk.sh </dev/null || echo 'Retarget update failed. Check the bundled SDK and retry.' >&2
HOOK
    chmod +x "$target"
  done
  exit 0
fi
exec python3 "$dir/install_retarget_sdk.py" "$@"
