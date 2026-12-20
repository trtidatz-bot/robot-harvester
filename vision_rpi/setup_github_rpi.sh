#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Robot Harvester - Thiet lap dong bo GitHub 1 lan dau tren Raspberry Pi 4B
# Vi du:
#   bash setup_github_rpi.sh --repo git@github.com:<user>/<repo>.git --gen-deploy-key
#   bash setup_github_rpi.sh --repo https://github.com/<user>/<repo>.git --branch main
# ==============================================================================

REPO_URL=""
BRANCH="main"
TARGET_DIR="${HOME}/robot_harvester"
FULL_CLONE=false
GEN_DEPLOY_KEY=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --repo)
      REPO_URL="${2:-}"
      shift 2
      ;;
    --branch)
      BRANCH="${2:-main}"
      shift 2
      ;;
    --dir)
      TARGET_DIR="${2:-$TARGET_DIR}"
      shift 2
      ;;
    --full-clone)
      FULL_CLONE=true
      shift
      ;;
    --gen-deploy-key)
      GEN_DEPLOY_KEY=true
      shift
      ;;
    -h|--help)
      echo "Su dung: bash setup_github_rpi.sh --repo <GITHUB_URL> [tuy chon]"
      echo "  --repo <URL>       URL GitHub repo (SSH hoac HTTPS) - bat buoc"
      echo "  --branch <name>    Nhanh mac dinh (mac dinh: main)"
      echo "  --dir <path>       Thu muc cai dat tren Pi (mac dinh: ~/robot_harvester)"
      echo "  --full-clone       Tai toan bo repo (mac dinh chi sparse-checkout vision_rpi/)"
      echo "  --gen-deploy-key   Tao SSH Deploy Key Read-Only cho repo Private"
      exit 0
      ;;
    *)
      echo "[LOI] Tham so khong hop le: $1" >&2
      exit 1
      ;;
  esac
done

if ! command -v git >/dev/null 2>&1; then
  echo "[1/4] Chua co git, dang cai dat..."
  sudo apt-get update
  sudo apt-get install -y git
fi

if [[ "${GEN_DEPLOY_KEY}" == "true" ]]; then
  SSH_DIR="${HOME}/.ssh"
  KEY_PATH="${SSH_DIR}/id_ed25519_github_ro"
  SSH_CFG="${SSH_DIR}/config"
  mkdir -p "${SSH_DIR}"
  chmod 700 "${SSH_DIR}"

  if [[ ! -f "${KEY_PATH}" ]]; then
    ssh-keygen -t ed25519 -N "" -C "rpi-harvester-github-ro" -f "${KEY_PATH}"
  fi

  touch "${SSH_CFG}"
  chmod 600 "${SSH_CFG}"
  if ! grep -q "IdentityFile ${KEY_PATH}" "${SSH_CFG}" 2>/dev/null; then
    cat >> "${SSH_CFG}" <<EOF

Host github.com
    HostName github.com
    User git
    IdentityFile ${KEY_PATH}
    IdentitiesOnly yes
EOF
  fi

  echo "============================================================"
  echo " PUBLIC DEPLOY KEY (them vao GitHub -> Settings -> Deploy keys, CHI QUYEN READ-ONLY):"
  echo "============================================================"
  cat "${KEY_PATH}.pub"
  echo "============================================================"
  echo ""
fi

if [[ -z "${REPO_URL}" ]]; then
  if [[ "${GEN_DEPLOY_KEY}" == "true" ]]; then
    echo "[XONG] Da tao Deploy Key. Sau khi them key len GitHub, chay lai kem --repo <SSH_URL>."
    exit 0
  fi
  echo "[LOI] Vui long truyen --repo <GITHUB_URL>." >&2
  exit 1
fi

BACKUP_DIR=""
restore_local_configs() {
  if [[ -n "${BACKUP_DIR}" && -d "${BACKUP_DIR}" ]]; then
    mkdir -p "${TARGET_DIR}/vision_rpi"
    for fname in calib_c930e.json fruit_lab_config.json; do
      if [[ -f "${BACKUP_DIR}/${fname}" ]]; then
        cp -a "${BACKUP_DIR}/${fname}" "${TARGET_DIR}/vision_rpi/${fname}"
        echo "  -> Da khoi phuc file local: ${TARGET_DIR}/vision_rpi/${fname}"
      fi
    done
    rm -rf "${BACKUP_DIR}"
  fi
}
trap restore_local_configs EXIT

if [[ -d "${TARGET_DIR}/.git" ]]; then
  echo "[2/4] Thu muc '${TARGET_DIR}' da la git repo. Dang cap nhat remote & fetch..."
  if git -C "${TARGET_DIR}" remote get-url origin >/dev/null 2>&1; then
    git -C "${TARGET_DIR}" remote set-url origin "${REPO_URL}"
  else
    git -C "${TARGET_DIR}" remote add origin "${REPO_URL}"
  fi
  if [[ "${FULL_CLONE}" == "false" ]]; then
    git -C "${TARGET_DIR}" sparse-checkout init --cone || true
    git -C "${TARGET_DIR}" sparse-checkout set vision_rpi docs/uart_protocol.md .vscode || true
  fi
  git -C "${TARGET_DIR}" fetch --prune origin "${BRANCH}"
  git -C "${TARGET_DIR}" checkout -B "${BRANCH}" "origin/${BRANCH}"
else
  # Sao luu file calib local neu thu muc da ton tai tu ban chep SCP truoc do
  if [[ -d "${TARGET_DIR}/vision_rpi" ]]; then
    BACKUP_DIR="$(mktemp -d)"
    for fname in calib_c930e.json fruit_lab_config.json; do
      if [[ -f "${TARGET_DIR}/vision_rpi/${fname}" ]]; then
        cp -a "${TARGET_DIR}/vision_rpi/${fname}" "${BACKUP_DIR}/${fname}"
        echo "  -> Da sao luu tam: ${fname}"
      fi
    done
    echo "[2/4] Khoi tao git trong thu muc hien co '${TARGET_DIR}'..."
    git -C "${TARGET_DIR}" init -b "${BRANCH}"
    git -C "${TARGET_DIR}" remote add origin "${REPO_URL}"
    if [[ "${FULL_CLONE}" == "false" ]]; then
      git -C "${TARGET_DIR}" config core.sparseCheckout true
      mkdir -p "${TARGET_DIR}/.git/info"
      cat > "${TARGET_DIR}/.git/info/sparse-checkout" <<'EOF'
/vision_rpi/
/docs/uart_protocol.md
/.vscode/
EOF
    fi
    git -C "${TARGET_DIR}" fetch --prune origin "${BRANCH}"
    git -C "${TARGET_DIR}" reset --hard "origin/${BRANCH}"
  else
    echo "[2/4] Clone moi repo tu GitHub vao '${TARGET_DIR}'..."
    mkdir -p "$(dirname "${TARGET_DIR}")"
    if [[ "${FULL_CLONE}" == "false" ]]; then
      git clone --filter=blob:none --no-checkout --branch "${BRANCH}" "${REPO_URL}" "${TARGET_DIR}"
      git -C "${TARGET_DIR}" sparse-checkout init --cone
      git -C "${TARGET_DIR}" sparse-checkout set vision_rpi docs/uart_protocol.md .vscode
      git -C "${TARGET_DIR}" checkout "${BRANCH}"
    else
      git clone --branch "${BRANCH}" "${REPO_URL}" "${TARGET_DIR}"
    fi
  fi
fi

restore_local_configs
BACKUP_DIR=""

echo "[3/4] Cap quyen thuc thi cho cac script..."
chmod +x "${TARGET_DIR}/vision_rpi/"*.sh 2>/dev/null || true

echo "[4/4] Hoan tat thiet lap GitHub Sync tren Raspberry Pi 4B!"
echo ""
echo "BUOC TIEP THEO:"
echo "  1) Cap nhat systemd service & quyen sudoers restart service:"
echo "     sudo bash ${TARGET_DIR}/vision_rpi/setup_rpi.sh"
echo "  2) Tu lan sau, cap nhat code bang 1 trong 2 cach:"
echo "     - Bam nut 'Dong bo GitHub' tai http://thha.local:5000/ (khi STANDBY)"
echo "     - Hoac chay: bash ${TARGET_DIR}/vision_rpi/sync_github.sh"
