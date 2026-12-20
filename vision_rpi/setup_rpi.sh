#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Robot Harvester - Script cai dat & toi uu Raspberry Pi 4B (4GB RAM, 64-bit)
# He dieu hanh muc tieu: Raspberry Pi OS Lite 64-bit (Debian 13 Trixie)
# Chay bang lenh: sudo bash setup_rpi.sh [--skip-service]
# ==============================================================================

SKIP_SERVICE=false
for arg in "$@"; do
  case "${arg}" in
    --skip-service)
      SKIP_SERVICE=true
      ;;
    *)
      echo "[LOI] Tham so khong hop le: ${arg}. Ho tro: --skip-service"
      exit 1
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ ${EUID} -ne 0 ]]; then
  echo "[LOI] Vui long chay script bang quyen sudo: sudo bash $0"
  exit 1
fi

TARGET_USER="${SUDO_USER:-${USER:-admin}}"
TARGET_HOME="$(getent passwd "${TARGET_USER}" | cut -d: -f6 || true)"
if [[ -z "${TARGET_HOME}" || ! -d "${TARGET_HOME}" ]]; then
  echo "[LOI] Khong xac dinh duoc thu muc home cho user '${TARGET_USER}'."
  exit 1
fi

if [[ -d /boot/firmware ]]; then
  BOOT_DIR="/boot/firmware"
elif [[ -d /boot ]]; then
  BOOT_DIR="/boot"
else
  echo "[LOI] Khong tim thay thu muc boot (/boot/firmware hoac /boot)."
  exit 1
fi

CONFIG_FILE="${BOOT_DIR}/config.txt"
CMDLINE_FILE="${BOOT_DIR}/cmdline.txt"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"

echo "============================================================"
echo " Robot Harvester - Setup Raspberry Pi 4B"
echo " User thuc thi : ${TARGET_USER} (${TARGET_HOME})"
echo " Thu muc boot  : ${BOOT_DIR}"
echo "============================================================"

# ------------------------------------------------------------------------------
# 1. Bat UART phan cung (GPIO14/15 -> PL011 /dev/ttyAMA0) & tat Serial Console
# ------------------------------------------------------------------------------
echo "[1/5] Cau hinh UART phan cung & tat Serial Console..."

if [[ ! -f "${CONFIG_FILE}" || ! -f "${CMDLINE_FILE}" ]]; then
  echo "[LOI] Thieu file ${CONFIG_FILE} hoac ${CMDLINE_FILE}."
  exit 1
fi

cp -a "${CONFIG_FILE}" "${CONFIG_FILE}.bak.${TIMESTAMP}"
cp -a "${CMDLINE_FILE}" "${CMDLINE_FILE}.bak.${TIMESTAMP}"

# Vo hieu hoa enable_uart=0 neu co trong config.txt
sed -i -E 's/^[[:space:]]*enable_uart=0[[:space:]]*$/# enable_uart=0 (disabled by robot-harvester)/' "${CONFIG_FILE}"

# Xoa khoi cau hinh cu neu script da chay truoc do (idempotent)
sed -i '/^# BEGIN ROBOT_HARVESTER$/,/^# END ROBOT_HARVESTER$/d' "${CONFIG_FILE}"

cat >> "${CONFIG_FILE}" <<'EOF'
# BEGIN ROBOT_HARVESTER
[all]
enable_uart=1
dtoverlay=disable-bt
# Ghi chu: camera_auto_detect=1 mac dinh ho tro OV5647 (Camera RPi V1.3 OV5647 5MP - doc QR khe ray 200mm).
# Neu cam CSI khong tu nhan, doi camera_auto_detect=0 va bo comment dong duoi:
# dtoverlay=ov5647
# END ROBOT_HARVESTER
EOF

# Xoa console=serial0/ttyAMA0/ttyS0 khoi cmdline.txt nhung giu nguyen 1 dong duy nhat
TMP_CMDLINE="$(mktemp)"
tr '\n' ' ' < "${CMDLINE_FILE}" \
  | sed -E 's/[[:space:]]*console=(serial0|ttyAMA0|ttyS0),[0-9]+//g' \
  | sed -E 's/[[:space:]]+/ /g; s/^[[:space:]]+//; s/[[:space:]]+$//' > "${TMP_CMDLINE}"
printf '\n' >> "${TMP_CMDLINE}"
cat "${TMP_CMDLINE}" > "${CMDLINE_FILE}"
rm -f "${TMP_CMDLINE}"

# Tat cac service Serial Console & Bluetooth de giu sach /dev/ttyAMA0
for unit in \
  serial-getty@ttyAMA0.service \
  serial-getty@serial0.service \
  serial-getty@ttyS0.service \
  hciuart.service \
  bluetooth.service
do
  systemctl disable --now "${unit}" >/dev/null 2>&1 || true
done

# Cap quyen GPIO/UART/Camera cho user thuong
usermod -aG dialout,video,gpio "${TARGET_USER}" || true

# ------------------------------------------------------------------------------
# 2. Cai dat thu vien Vision, QR, Camera & UART (tuong thich Debian 13 Trixie)
# ------------------------------------------------------------------------------
echo "[2/5] Cap nhat APT & cai dat thu vien he thong..."

export DEBIAN_FRONTEND=noninteractive
apt-get update

if apt-cache show libzbar0t64 >/dev/null 2>&1; then
  ZBAR_PKG="libzbar0t64"
else
  ZBAR_PKG="libzbar0"
fi

apt-get install -y \
  python3 \
  python3-pip \
  python3-venv \
  python3-opencv \
  python3-numpy \
  python3-serial \
  python3-pil \
  v4l-utils \
  "${ZBAR_PKG}" \
  zbar-tools \
  git \
  usbutils \
  htop

# Cai picamera2 khong keo theo goi GUI nang
apt-get install -y --no-install-recommends python3-picamera2

if apt-cache show rpicam-apps-lite >/dev/null 2>&1; then
  apt-get install -y --no-install-recommends rpicam-apps-lite
elif apt-cache show libcamera-apps-lite >/dev/null 2>&1; then
  apt-get install -y --no-install-recommends libcamera-apps-lite
fi

# Tao Python venv ke thua goi APT (cv2, picamera2, numpy, serial) de cai pyzbar chuan PEP 668
VENV_DIR="${TARGET_HOME}/robot_venv"
echo "[3/5] Tao Python venv (${VENV_DIR}) & cai dat pyzbar..."

if [[ ! -d "${VENV_DIR}" ]]; then
  sudo -u "${TARGET_USER}" python3 -m venv --system-site-packages "${VENV_DIR}"
fi
sudo -u "${TARGET_USER}" "${VENV_DIR}/bin/pip" install --no-cache-dir --upgrade pip
sudo -u "${TARGET_USER}" "${VENV_DIR}/bin/pip" install --no-cache-dir pyzbar

# ------------------------------------------------------------------------------
# 4. Toi uu bo nho (4GB RAM + Debian 13 zram) & thoi gian boot (< 30s)
#    Da bo hoan toan OverlayFS de dong bo code linh hoat qua GitHub.
# ------------------------------------------------------------------------------
echo "[4/5] Toi uu bo nho RAM/Swap, log & dich vu nen..."

mkdir -p /etc/sysctl.d
cat > /etc/sysctl.d/99-robot-harvester.conf <<'EOF'
# Uu tien toi da 4GB RAM vat ly, chi day sang zram khi can thiet
vm.swappiness=10
vm.vfs_cache_pressure=50
EOF
sysctl --system >/dev/null 2>&1 || true

# Kiem tra Swap: Debian 13 Trixie mac dinh dung zram (nen tren RAM, khong mon the SD)
if swapon --show | grep -qi "zram"; then
  echo "  -> Phat hien zram dang hoat dong: giu nguyen zram (nen tren RAM, giam ghi the SD)."
elif [[ -f /etc/dphys-swapfile ]]; then
  echo "  -> Cau hinh dphys-swapfile ve 512MB..."
  sed -i -E 's/^#?CONF_SWAPSIZE=.*/CONF_SWAPSIZE=512/' /etc/dphys-swapfile
  systemctl restart dphys-swapfile >/dev/null 2>&1 || true
fi

# Gioi han dung luong log systemd-journald
mkdir -p /etc/systemd/journald.conf.d
cat > /etc/systemd/journald.conf.d/99-robot-harvester.conf <<'EOF'
[Journal]
SystemMaxUse=32M
RuntimeMaxUse=32M
EOF
systemctl restart systemd-journald >/dev/null 2>&1 || true

# Tat dich vu/timer thua de boot nhanh < 30s (GIU NGUYEN ssh, NetworkManager, wpa_supplicant, avahi-daemon)
for unit in \
  ModemManager.service \
  triggerhappy.service \
  apt-daily.timer \
  apt-daily-upgrade.timer \
  man-db.timer
do
  systemctl disable --now "${unit}" >/dev/null 2>&1 || true
done

# ------------------------------------------------------------------------------
# 5. Cai dat & kich hoat systemd service tu dong chay 2 camera khi RPi boot
# ------------------------------------------------------------------------------
chmod +x "${SCRIPT_DIR}/"*.sh >/dev/null 2>&1 || true

# Cap quyen NOPASSWD toi thieu cho user chi de restart robot-vision.service (phuc vu GitHub Sync)
SUDOERS_FILE="/etc/sudoers.d/robot-harvester-vision"
TMP_SUDOERS="$(mktemp)"
cat > "${TMP_SUDOERS}" <<EOF
${TARGET_USER} ALL=(root) NOPASSWD: /bin/systemctl restart robot-vision.service, /usr/bin/systemctl restart robot-vision.service
EOF
chmod 440 "${TMP_SUDOERS}"
if command -v visudo >/dev/null 2>&1 && visudo -cf "${TMP_SUDOERS}" >/dev/null 2>&1; then
  mv "${TMP_SUDOERS}" "${SUDOERS_FILE}"
  chmod 440 "${SUDOERS_FILE}"
  echo "  -> Da cap quyen sudo NOPASSWD toi thieu de restart robot-vision.service (GitHub Sync)."
else
  rm -f "${TMP_SUDOERS}"
  echo "  -> [CANH BAO] Khong tao duoc sudoers (visudo kiem tra that bai)."
fi

if [[ "${SKIP_SERVICE}" == "false" ]]; then
  echo "[5/5] Cai dat & kich hoat robot-vision.service..."
  SERVICE_FILE="/etc/systemd/system/robot-vision.service"
  cat > "${SERVICE_FILE}" <<EOF
[Unit]
Description=Robot Harvester Dual-Camera Vision & UART1 Health Service
After=network.target
Wants=network.target

[Service]
Type=simple
User=${TARGET_USER}
Group=${TARGET_USER}
WorkingDirectory=${SCRIPT_DIR}
Environment=PYTHONUNBUFFERED=1
ExecStart="${VENV_DIR}/bin/python" "${SCRIPT_DIR}/camera_stream.py"
Restart=always
RestartSec=3
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF
  systemctl daemon-reload
  systemctl enable robot-vision.service
  systemctl restart robot-vision.service >/dev/null 2>&1 || true
else
  echo "[5/5] Bo qua cai dat robot-vision.service (--skip-service)."
fi

echo ""
echo "============================================================"
echo " HOAN TAT CAI DAT ROBOT HARVESTER!"
echo "============================================================"
echo "Da thuc hien:"
echo "  1. Bat UART phan cung (GPIO14/15 -> /dev/ttyAMA0, /dev/serial0) & tat Serial Console."
echo "  2. Cai OpenCV, numpy, pyserial, v4l-utils, picamera2, rpicam-apps-lite & pyzbar."
echo "     Python venv tai: ${VENV_DIR}"
echo "  3. Toi uu RAM 4GB (vm.swappiness=10, giu zram neu co, gioi han journald 32M, tat timer/service thua)."
if [[ "${SKIP_SERVICE}" == "false" ]]; then
  echo "  4. Da cai & bat tu khoi dong systemd: robot-vision.service"
else
  echo "  4. Da bo qua cai dat systemd service theo co --skip-service."
fi
echo "  5. Da bo hoan toan OverlayFS; dong bo code qua GitHub bang 'vision_rpi/sync_github.sh' hoac Web Dashboard (khi STANDBY)."
echo ""
echo "BUOC TIEP THEO:"
echo "  1) Khoi dong lai Pi de ap dung UART & quyen nhom:  sudo reboot"
echo "  2) Sau khi SSH lai, kiem tra he thong:"
echo "     ls -l /dev/serial0 /dev/ttyAMA0"
echo "     ~/robot_venv/bin/python -c \"import cv2, pyzbar, picamera2, serial; print('ALL_LIBS_OK')\""
echo "     sudo systemctl status robot-vision.service"
echo "============================================================"
