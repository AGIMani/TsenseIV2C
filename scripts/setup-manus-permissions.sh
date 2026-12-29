#!/usr/bin/env bash
# Install the MANUS rule once, including when a temporary USB ACL is still valid.
set -euo pipefail
case "${1:-}" in
  ''|--if-connected|--check) ;;
  *) echo "用法：bash $0 [--if-connected | --check]" >&2; exit 2 ;;
esac
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
rule="$directory/../migration/ubuntu/70-manus-hid.rules"
target=/etc/udev/rules.d/70-manus-hid.rules
devices=()
for device in /sys/bus/usb/devices/*; do
  [[ -r "$device/idVendor" && -r "$device/idProduct" ]] || continue
  case "$(<"$device/idVendor"):$(<"$device/idProduct")" in
    3325:*|1915:83fd) devices+=("$device") ;;
  esac
done
if [[ ${1:-} == --if-connected && ${#devices[@]} == 0 ]]; then
  exit 0
fi

if cmp -s -- "$rule" "$target"; then
  if [[ ${1:-} == --check ]]; then echo 'MANUS USB 永久规则已安装。'; fi
  exit 0
fi
if [[ ${1:-} == --check ]]; then
  echo 'MANUS USB 永久规则未安装或与项目不同。' >&2
  exit 1
fi
if [[ -e "$target" || -L "$target" ]]; then
  echo "已有其他 MANUS 规则，已保留，请检查 $target" >&2
  exit 1
fi

echo '首次配置 MANUS USB 永久权限，安装系统 udev 规则需要 sudo。' >&2
admin=(sudo)
if [[ ! -t 0 ]]; then admin+=(-n); fi
"${admin[@]}" install -m 0644 -- "$rule" "$target"
"${admin[@]}" udevadm control --reload-rules
for device in "${devices[@]}"; do
  [[ -d "$device" ]] || continue
  "${admin[@]}" udevadm trigger --action=change --settle --parent-match="$device" \
    --subsystem-match=usb --subsystem-match=hidraw
done
echo 'MANUS USB 永久规则已安装，重新插拔后自动授权。'
