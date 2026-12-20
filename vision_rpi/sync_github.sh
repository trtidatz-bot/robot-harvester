#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Robot Harvester - Dong bo code tu GitHub tren Raspberry Pi 4B (khong OverlayFS)
# Chay thu cong: bash vision_rpi/sync_github.sh [--branch main] [--no-restart]
# Ma thoat:
#   0 = OK (UP_TO_DATE hoac UPDATED)
#   1 = Loi chung / tham so / thieu git repo
#   3 = Tu choi dong bo vi tran dau dang chay (match_active == 1)
#   4 = Loi cu phap Python sau pull (da tu dong rollback ve commit cu)
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REMOTE="origin"
BRANCH=""
SERVICE_NAME="robot-vision.service"
NO_RESTART=false
SKIP_SYNTAX_CHECK=false
FORCE_DURING_MATCH=false
STATUS_URL="http://127.0.0.1:5000/api/sensors"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --branch)
      BRANCH="${2:-}"
      shift 2
      ;;
    --remote)
      REMOTE="${2:-origin}"
      shift 2
      ;;
    --repo-dir)
      REPO_DIR="${2:-$REPO_DIR}"
      shift 2
      ;;
    --service)
      SERVICE_NAME="${2:-$SERVICE_NAME}"
      shift 2
      ;;
    --status-url)
      STATUS_URL="${2:-$STATUS_URL}"
      shift 2
      ;;
    --no-restart)
      NO_RESTART=true
      shift
      ;;
    --skip-syntax-check)
      SKIP_SYNTAX_CHECK=true
      shift
      ;;
    --force-during-match)
      FORCE_DURING_MATCH=true
      shift
      ;;
    -h|--help)
      echo "Su dung: bash vision_rpi/sync_github.sh [tuy chon]"
      echo "  --branch <name>       Nhanh GitHub can keo (mac dinh: nhanh hien tai hoac main)"
      echo "  --remote <name>       Ten remote (mac dinh: origin)"
      echo "  --repo-dir <path>     Duong dan repo tren Pi"
      echo "  --service <name>      Ten systemd service (mac dinh: robot-vision.service)"
      echo "  --no-restart          Khong tu khoi dong lai service sau khi cap nhat"
      echo "  --skip-syntax-check   Bo qua kiem tra py_compile"
      echo "  --force-during-match  Bo qua kiem tra match_active qua HTTP (chi dung khi HTTP da khoa 403)"
      exit 0
      ;;
    *)
      echo "[GIT-SYNC][ERR] Tham so khong hop le: $1" >&2
      exit 1
      ;;
  esac
done

# 1. Chan dong bo khi tran dau dang chay (match_active == 1)
if [[ "${FORCE_DURING_MATCH}" == "false" ]]; then
  if command -v python3 >/dev/null 2>&1; then
    MATCH_LOCKED="$(python3 - "${STATUS_URL}" <<'PY' 2>/dev/null || echo "0"
import json, sys, urllib.request
url = sys.argv[1]
try:
    with urllib.request.urlopen(url, timeout=1.5) as resp:
        data = json.loads(resp.read().decode("utf-8"))
    locked = bool((data.get("safety") or {}).get("match_active", False))
    print("1" if locked else "0")
except Exception:
    print("0")
PY
)"
    if [[ "${MATCH_LOCKED}" == "1" ]]; then
      echo "[GIT-SYNC][LOCKED] Tu choi dong bo GitHub khi tran dau dang chay (match_active == 1)." >&2
      exit 3
    fi
  fi
fi

# 2. Kiem tra git va repo hop le
if ! command -v git >/dev/null 2>&1; then
  echo "[GIT-SYNC][ERR] Chua cai dat 'git'. Chay: sudo apt install -y git" >&2
  exit 1
fi

if ! git -C "${REPO_DIR}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  echo "[GIT-SYNC][ERR] Thu muc '${REPO_DIR}' khong phai git repository hop le." >&2
  exit 1
fi

if [[ -z "${BRANCH}" ]]; then
  BRANCH="$(git -C "${REPO_DIR}" rev-parse --abbrev-ref HEAD 2>/dev/null || true)"
  if [[ -z "${BRANCH}" || "${BRANCH}" == "HEAD" ]]; then
    BRANCH="main"
  fi
fi

# 3. Luu commit hien tai de ho tro rollback khi loi cu phap
OLD_SHA="$(git -C "${REPO_DIR}" rev-parse HEAD)"
START_TS="$(date +%s)"
export GIT_TERMINAL_PROMPT=0
export GIT_HTTP_LOW_SPEED_LIMIT=1000
export GIT_HTTP_LOW_SPEED_TIME=15
if [[ -z "${GIT_SSH_COMMAND:-}" ]]; then
  export GIT_SSH_COMMAND="ssh -o ConnectTimeout=10 -o ServerAliveInterval=5 -o BatchMode=yes"
fi
echo "[GIT-SYNC] Dang fetch ${REMOTE}/${BRANCH} tai ${REPO_DIR} (HEAD=${OLD_SHA:0:7})..."

if ! git -C "${REPO_DIR}" fetch --prune "${REMOTE}" "${BRANCH}"; then
  echo "[GIT-SYNC][ERR] Khong the fetch tu ${REMOTE}/${BRANCH}. Kiem tra Internet / Deploy Key." >&2
  exit 1
fi

TARGET_SHA="$(git -C "${REPO_DIR}" rev-parse "${REMOTE}/${BRANCH}")"

# 4. Neu khong co commit moi -> thoat 0, khong restart service
if [[ "${OLD_SHA}" == "${TARGET_SHA}" ]]; then
  SUBJECT="$(git -C "${REPO_DIR}" log -1 --pretty=%s "${OLD_SHA}" 2>/dev/null || true)"
  ELAPSED="$(( $(date +%s) - START_TS ))"
  echo "[GIT-SYNC] UP_TO_DATE ${OLD_SHA:0:7} (${BRANCH}) ${SUBJECT} (elapsed ${ELAPSED}s)"
  exit 0
fi

# 5. Cap nhat code (KHONG dung 'git clean -fdx' de giu nguyen calib_c930e.json & file .gitignore)
if ! git -C "${REPO_DIR}" reset --hard "${REMOTE}/${BRANCH}"; then
  echo "[GIT-SYNC][ERR] git reset --hard that bai." >&2
  exit 1
fi

# Dam bao quyen thuc thi cho cac script shell trong vision_rpi/
chmod +x "${REPO_DIR}/vision_rpi/"*.sh 2>/dev/null || true

# 6. Kiem tra cu phap Python va tu rollback neu co loi
if [[ "${SKIP_SYNTAX_CHECK}" == "false" ]]; then
  PY_BIN="${HOME}/robot_venv/bin/python"
  if [[ ! -x "${PY_BIN}" ]]; then
    PY_BIN="python3"
  fi
  PY_FILES=()
  while IFS= read -r -d '' f; do
    PY_FILES+=("$f")
  done < <(find "${REPO_DIR}/vision_rpi" -maxdepth 1 -name '*.py' -print0)

  if [[ ${#PY_FILES[@]} -gt 0 ]]; then
    if ! "${PY_BIN}" -m py_compile "${PY_FILES[@]}"; then
      echo "[GIT-SYNC][ERR] Loi cu phap Python o commit ${TARGET_SHA:0:7}! Dang rollback ve ${OLD_SHA:0:7}..." >&2
      git -C "${REPO_DIR}" reset --hard "${OLD_SHA}" || true
      chmod +x "${REPO_DIR}/vision_rpi/"*.sh 2>/dev/null || true
      exit 4
    fi
  fi
fi

SUBJECT="$(git -C "${REPO_DIR}" log -1 --pretty=%s "${TARGET_SHA}" 2>/dev/null || true)"
ELAPSED="$(( $(date +%s) - START_TS ))"
echo "[GIT-SYNC] UPDATED ${OLD_SHA:0:7} -> ${TARGET_SHA:0:7} (${BRANCH}) ${SUBJECT} (elapsed ${ELAPSED}s)"

# 7. Khoi dong lai systemd service (neu duoc yeu cau)
if [[ "${NO_RESTART}" == "false" ]]; then
  if sudo -n systemctl restart "${SERVICE_NAME}" >/dev/null 2>&1; then
    echo "[GIT-SYNC] RESTARTED ${SERVICE_NAME}"
  else
    echo "[GIT-SYNC][WARN] Khong co quyen sudo khong mat khau de restart ${SERVICE_NAME}."
    echo "  -> Chay thu cong: sudo systemctl restart ${SERVICE_NAME}"
  fi
fi

exit 0
