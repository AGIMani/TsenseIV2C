#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd -P)"
source "$SCRIPT_DIR/common.sh"
hand_require_venv track
# Install the bundled SDK if needed. Diagnostics only verify the installed copy.
case " $* " in
  *" --help "*|*" -h "*) ;;
  *" --check "*) bash "$SCRIPT_DIR/install-retarget-sdk.sh" --check ;;
  *)
    sdk_args=()
    if [[ "${HAND_RETARGET_OFFLINE:-0}" == 1 ]]; then sdk_args=(--check); fi
    bash "$SCRIPT_DIR/install-retarget-sdk.sh" "${sdk_args[@]}" >&2
    ;;
esac
hand_prepare_serial_permissions "$@"

# Save the H7 direct-link address in the wired profile so it survives a link flap.
hand_prepare_ethernet() {
  local profile="${HAND_ETH_PROFILE:-Wuji Left}" address=192.168.192.1/24
  local uuid saved device active
  command -v nmcli >/dev/null || return 0
  uuid="$(nmcli -g connection.uuid connection show id "$profile" 2>/dev/null)" || return 0
  [[ -n "$uuid" && "$uuid" != *$'\n'* ]] || return 1
  [[ "$(nmcli -g connection.type connection show uuid "$uuid")" == 802-3-ethernet ]] || return 1
  saved="$(nmcli -g ipv4.addresses connection show uuid "$uuid")" || return 1
  if ! tr ', |' '\n' <<<"$saved" | grep -Fxq "$address"; then
    nmcli connection modify uuid "$uuid" +ipv4.addresses "$address" || return 1
    printf '已为有线连接 %s 保存机械手直连地址 %s。\n' "$profile" "$address"
  fi
  # An inactive profile will pick up the address when the cable is plugged in.
  device="$(nmcli -g GENERAL.DEVICES connection show uuid "$uuid")" || return 1
  [[ -n "$device" ]] || return 0
  active="$(nmcli -g IP4.ADDRESS device show "$device")" || return 1
  if ! tr ', |' '\n' <<<"$active" | grep -Fxq "$address"; then
    nmcli device reapply "$device" || return 1
  fi
}
case " $* " in
  *" --check "*|*" --help "*|*" -h "*|*" --public "*) ;;
  *)
    if ! hand_prepare_ethernet >&2; then
      echo '机械手直连网口配置未完成，工作台将继续启动。请检查有线连接和 NetworkManager 权限。' >&2
    fi ;;
esac

case " $* " in
  *" --check "*|*" --help "*|*" -h "*|*" --public "*) ;;
  *" --manus-mode local "*|*" --manus-mode=local "*|*" --manus-mode remote "*|*" --manus-mode=remote "*) ;;
  *)
    if ! bash "$SCRIPT_DIR/setup-manus-permissions.sh" --if-connected >&2; then
      echo 'MANUS USB 授权未完成，网页将继续启动。可在终端运行 bash scripts/setup-manus-permissions.sh 重试。' >&2
    fi ;;
esac
if [[ -d /usr/lib/ultraleap-hand-tracking-service ]]; then
  export LD_LIBRARY_PATH="/usr/lib/ultraleap-hand-tracking-service${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export MUJOCO_GL=disable
if [[ -z "${LEAPSDK_INSTALL_LOCATION:-}" ]]; then
  LEAPSDK_INSTALL_LOCATION="$("$HAND_PYTHON" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
  export LEAPSDK_INSTALL_LOCATION
fi
network_args=(--host 127.0.0.1)
auto_https=1
# Keep diagnostics offline and preserve explicitly configured deployments.
for arg in "$@"; do
  case "$arg" in
    --check|--help|-h|--public|--host|--host=*|--tls-cert|--tls-cert=*|--tls-key|--tls-key=*) auto_https=0 ;;
  esac
done
if [[ "$auto_https" == 1 ]]; then
  QUEST_ADDRESS="$("$HAND_PYTHON" "$HAND_PROJECT_ROOT/scripts/prepare_quest_https.py")"
  QUEST_TLS_DIR="$HAND_PROJECT_ROOT/runtime/ubuntu/quest-tls"
  if [[ -n "$QUEST_ADDRESS" ]]; then
    network_args=(--host 0.0.0.0 --allowed-host "$QUEST_ADDRESS")
  fi
  network_args+=(--tls-cert "$QUEST_TLS_DIR/server.crt" --tls-key "$QUEST_TLS_DIR/server.key")
fi
wuji_args=()
if [[ -n "${WUJI_DEVICE_ADDRESS:-}" ]]; then wuji_args+=(--wuji-address "$WUJI_DEVICE_ADDRESS"); fi
if [[ -n "${WUJI_DEVICE_SERIAL:-}" ]]; then wuji_args+=(--wuji-serial "$WUJI_DEVICE_SERIAL"); fi
exec "$HAND_PYTHON" "$HAND_PROJECT_ROOT/scripts/restart_local_service.py" track \
  "$HAND_PYTHON" online_control/online_motion_track/server.py \
  "${network_args[@]}" --port 8766 --log-dir "$HAND_PROJECT_ROOT/logs/control_sessions" --no-open \
  "${wuji_args[@]}" "$@"
