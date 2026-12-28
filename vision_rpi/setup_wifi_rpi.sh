#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Robot Harvester - Quan ly profile Wi-Fi / Hotspot tren RPi 4B (Debian 13 Trixie)
# Dung NetworkManager (nmcli) de tu dong chuyen mang & tat Wi-Fi Power Save.
#
# Bang do uu tien khuyen nghi (chua san 5 slot cho Hotspot dien thoai khac):
#   100          : Hotspot chinh (TiDi)
#   95,90,85,80,75: 5 slot chua san cho cac Hotspot dien thoai du phong
#   60           : Wi-Fi CoLamMoiCoAn
#   50           : Wi-Fi laptop (Thao Nguyen)
#
# Vi du:
#   sudo bash vision_rpi/setup_wifi_rpi.sh --show
#   sudo bash vision_rpi/setup_wifi_rpi.sh --ssid "Hotspot_Doi_24GHz" --pass "matkhau" --priority 95
# ==============================================================================

SHOW_ONLY=false
WIFI_SSID=""
WIFI_PASS=""
PRIORITY=50

while [[ $# -gt 0 ]]; do
  case "$1" in
    --show)
      SHOW_ONLY=true
      shift
      ;;
    --ssid)
      WIFI_SSID="${2:-}"
      shift 2
      ;;
    --pass)
      WIFI_PASS="${2:-}"
      shift 2
      ;;
    --priority)
      PRIORITY="${2:-50}"
      shift 2
      ;;
    -h|--help)
      echo "Su dung:"
      echo "  sudo bash vision_rpi/setup_wifi_rpi.sh --show"
      echo "  sudo bash vision_rpi/setup_wifi_rpi.sh --ssid <SSID> --pass <PASS> [--priority 100]"
      echo ""
      echo "Luu y Hotspot: Bat bang tan 2.4 GHz (iPhone: Maximize Compatibility)"
      echo "de Raspberry Pi 4B va ESP32-S3 dung chung 1 mang duy nhat."
      echo "Bang uu tien goi y: TiDi=100 | 5 slot Hotspot=95,90,85,80,75 | CoLamMoiCoAn=60 | Laptop=50"
      exit 0
      ;;
    *)
      echo "[WIFI][ERR] Tham so khong hop le: $1" >&2
      exit 1
      ;;
  esac
done

if ! command -v nmcli >/dev/null 2>&1; then
  echo "[WIFI][ERR] Khong tim thay 'nmcli' (NetworkManager)." >&2
  exit 1
fi

if [[ "${SHOW_ONLY}" == "true" ]]; then
  echo "=== Danh sach profile Wi-Fi da luu ==="
  nmcli -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,DEVICE connection show
  echo ""
  echo "=== IP hien tai ==="
  hostname -I || true
  echo ""
  echo "=== Trang thai avahi-daemon (rpi-harvester.local) ==="
  systemctl is-active avahi-daemon 2>/dev/null || echo "inactive"
  echo ""
  echo "Luu y: Dung Hotspot 2.4 GHz de RPi 4B va ESP32-S3 cung ket noi."
  exit 0
fi

if [[ ${EUID} -ne 0 ]]; then
  echo "[WIFI][ERR] Vui long chay voi sudo: sudo bash $0 --ssid <SSID> --pass <PASS> [--priority 100]" >&2
  exit 1
fi

if [[ -z "${WIFI_SSID}" ]]; then
  echo "[WIFI][ERR] Thieu --ssid <SSID>." >&2
  exit 1
fi

if nmcli -t -f NAME connection show | grep -Fxq "${WIFI_SSID}"; then
  echo "[WIFI] Cap nhat profile da co: ${WIFI_SSID} (priority=${PRIORITY}, retries=inf, powersave=off)..."
  nmcli connection modify "${WIFI_SSID}" \
    connection.autoconnect yes \
    connection.autoconnect-priority "${PRIORITY}" \
    connection.autoconnect-retries 0 \
    802-11-wireless.powersave 2
  if [[ -n "${WIFI_PASS}" ]]; then
    nmcli connection modify "${WIFI_SSID}" \
      802-11-wireless-security.key-mgmt wpa-psk \
      802-11-wireless-security.psk "${WIFI_PASS}"
  fi
else
  echo "[WIFI] Tao profile Wi-Fi/Hotspot moi: ${WIFI_SSID} (priority=${PRIORITY}, retries=inf, powersave=off)..."
  if [[ -n "${WIFI_PASS}" ]]; then
    nmcli connection add \
      type wifi \
      ifname wlan0 \
      con-name "${WIFI_SSID}" \
      ssid "${WIFI_SSID}" \
      wifi-sec.key-mgmt wpa-psk \
      wifi-sec.psk "${WIFI_PASS}" \
      connection.autoconnect yes \
      connection.autoconnect-priority "${PRIORITY}" \
      connection.autoconnect-retries 0 \
      802-11-wireless.powersave 2
  else
    nmcli connection add \
      type wifi \
      ifname wlan0 \
      con-name "${WIFI_SSID}" \
      ssid "${WIFI_SSID}" \
      connection.autoconnect yes \
      connection.autoconnect-priority "${PRIORITY}" \
      connection.autoconnect-retries 0 \
      802-11-wireless.powersave 2
  fi
fi

# Dam bao avahi-daemon bat de phan giai rpi-harvester.local
systemctl enable --now avahi-daemon >/dev/null 2>&1 || true

echo "[WIFI] Hoan tat! Neu dung Hotspot dien thoai, hay bat bang tan 2.4 GHz"
echo "       (iPhone: Maximize Compatibility) de ca RPi 4B va ESP32-S3 dung chung mang."
echo "       Kiem tra ket noi: bash vision_rpi/setup_wifi_rpi.sh --show"
