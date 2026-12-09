#!/usr/bin/env bash
# Configure a Linux SocketCAN interface for AgileX PiPER series arms.
# Usage:
#   ./scripts/setup_can.sh [can_name] [bitrate] [--serial <usb_serial>]
# Examples:
#   ./scripts/setup_can.sh can0 1000000
#   ./scripts/setup_can.sh can_piper 1000000 --serial YOUR_USB_CAN_SERIAL
set -eo pipefail

can_name="can_piper"
bitrate="1000000"
usb_serial=""

positional=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --serial)
            usb_serial="${2:?--serial requires a USB adapter serial number}"
            shift 2
            ;;
        -h|--help)
            sed -n '2,8p' "${BASH_SOURCE[0]}"
            exit 0
            ;;
        *)
            positional+=("$1")
            shift
            ;;
    esac
done

if (( ${#positional[@]} >= 1 )); then can_name="${positional[0]}"; fi
if (( ${#positional[@]} >= 2 )); then bitrate="${positional[1]}"; fi

resolve_iface() {
    if [[ -n "$usb_serial" ]]; then
        local -a matches=()
        local dev
        for dev in /sys/class/net/*; do
            [[ -r "$dev/device/../serial" && $(<"$dev/type") == 280 ]] || continue
            [[ $(<"$dev/device/../serial") == "$usb_serial" ]] && matches+=("${dev##*/}")
        done
        if (( ${#matches[@]} != 1 )); then
            echo "未找到唯一匹配的 USB-CAN（serial=$usb_serial），当前匹配 ${#matches[@]} 个。" >&2
            return 1
        fi
        printf '%s\n' "${matches[0]}"
        return 0
    fi
    if [[ -e "/sys/class/net/$can_name" ]]; then
        printf '%s\n' "$can_name"
        return 0
    fi
    local -a cans=()
    local dev
    for dev in /sys/class/net/*; do
        [[ -r "$dev/type" && $(<"$dev/type") == 280 ]] && cans+=("${dev##*/}")
    done
    if (( ${#cans[@]} == 1 )); then
        printf '%s\n' "${cans[0]}"
        return 0
    fi
    echo "未找到 CAN 接口 $can_name；当前检测到的 CAN 设备：${cans[*]:-无}。请指定接口名或 --serial。" >&2
    return 1
}

iface="$(resolve_iface)"
if [[ "$iface" == "$can_name" ]]; then
    details="$(ip -details link show dev "$can_name")"
    if (( $(<"/sys/class/net/$can_name/flags") & 1 )) &&
       [[ "$details" =~ [[:space:]]bitrate[[:space:]]+${bitrate}[[:space:]] ]]; then
        echo "CAN 接口 $can_name 已就绪（bitrate=$bitrate）。"
        exit 0
    fi
fi

sudo ip link set dev "$iface" down
if [[ "$iface" != "$can_name" ]]; then
    if [[ -e "/sys/class/net/$can_name" ]]; then
        echo "目标名称 $can_name 已被其他接口占用，请核对。" >&2
        exit 1
    fi
    sudo ip link set dev "$iface" name "$can_name"
fi
sudo ip link set dev "$can_name" type can bitrate "$bitrate"
sudo ip link set dev "$can_name" up
echo "CAN 接口 $can_name 启动完成（bitrate=$bitrate）。"
