#!/usr/bin/env python3
"""Kiểm tra đồng bộ chéo tự động toàn dự án Robot Harvester (Python stdlib).

Chạy trực tiếp:
    python scripts/verify_project_sync.py

Tự động được gọi trong `vision_rpi/push_github.ps1` và
`vision_rpi/tests/test_project_sync.py` để phát hiện lệch giữa:
  1. BOM (`docs/bom.csv` <-> `docs/bom.md` <-> `PROJECT_CONTEXT.md`)
  2. Pinout & an toàn (`firmware_esp32/include/pinout.h` <-> `docs/wiring_architecture.md`)
  3. UART1 MsgType (`firmware_esp32/include/uart_protocol.h` <-> `vision_rpi/uart_health.py` <-> `docs/uart_protocol.md`)
  4. Động học & Soft Limit (`firmware_esp32/include/arm_actuators.h` <-> `vision_rpi/vision_config.py` <-> `docs/arena_specs.md`)
  5. Camera & chuỗi lỗi thời (`AGENTS.md`, `PROJECT_CONTEXT.md`, `docs/`, `firmware_esp32/README.md`)
  6. Định dạng & script deploy (`docs/wiring_checklist.txt`, `vision_rpi/*.sh`)
"""

from __future__ import annotations

import csv
import math
import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

FORBIDDEN_GPIOS = {35, 36, 37, 43, 44, 45, 46}
REMOVED_BOM_TOKENS = ("AS5600", "TCA9548A", "LCD 1602", "VL53L1X", "TCRT5000", "MTS-102", "BX100")


def _read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def _elbow_interior_deg(sh_deg: float, el_deg: float) -> float:
    diff = abs(((el_deg - sh_deg + 180.0) % 360.0) - 180.0)
    return 180.0 - diff


def check_bom(root: Path = REPO_ROOT) -> list[str]:
    errors: list[str] = []
    bom_csv = root / "docs" / "bom.csv"
    bom_md = root / "docs" / "bom.md"
    ctx_md = root / "PROJECT_CONTEXT.md"
    if not (bom_csv.exists() and bom_md.exists() and ctx_md.exists()):
        return errors

    group_totals: dict[str, int] = {}
    item_count = 0
    with bom_csv.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            stt = (row.get("STT") or "").strip()
            group = (row.get("Nhóm") or "").strip()
            name = (row.get("Tên linh kiện") or "").strip()
            if not stt or group.startswith("Tổng") or stt.startswith("TỔNG"):
                continue
            if not (row.get("Số lượng") or "").strip() or not (row.get("Đơn giá thật (VNĐ)") or "").strip():
                continue
            try:
                qty = int(float(row["Số lượng"]))
                price = int(float(row["Đơn giá thật (VNĐ)"]))
            except ValueError:
                continue
            item_count += 1
            group_totals[group] = group_totals.get(group, 0) + qty * price
            name_upper = name.upper()
            # Loại bỏ các cụm ghi chú "(đã bỏ ...)" trước khi kiểm tra món đã xóa
            cleaned_name = re.sub(r"\([^)]*BỎ[^)]*\)", "", name_upper)
            cleaned_name = re.sub(r"THAY\s+AS5600", "", cleaned_name)
            for tok in REMOVED_BOM_TOKENS:
                if tok.upper() in cleaned_name:
                    errors.append(f"[BOM] Món đã loại '{tok}' vẫn xuất hiện trong tên linh kiện CSV ({stt}): {name}")

    total_vnd = sum(group_totals.values())
    reserve_vnd = 7_000_000 - total_vnd
    if item_count != 31:
        errors.append(f"[BOM] Số hạng mục CSV là {item_count}, kỳ vọng 31.")
    if total_vnd != 4_006_805:
        errors.append(f"[BOM] Tổng tiền CSV là {total_vnd:,} VNĐ, kỳ vọng 4,006,805 VNĐ.")
    if reserve_vnd != 2_993_195:
        errors.append(f"[BOM] Quỹ dự phòng CSV là {reserve_vnd:,} VNĐ, kỳ vọng 2,993,195 VNĐ.")

    md_text = _read_text(bom_md)
    ctx_text = _read_text(ctx_md)
    for label, text in (("docs/bom.md", md_text), ("PROJECT_CONTEXT.md", ctx_text)):
        if "4.006.805" not in text:
            errors.append(f"[BOM] Thiếu tổng tiền '4.006.805' trong {label}.")
        if "2.993.195" not in text:
            errors.append(f"[BOM] Thiếu quỹ dự phòng '2.993.195' trong {label}.")
    return errors


def check_pinout_and_safety(root: Path = REPO_ROOT) -> list[str]:
    errors: list[str] = []
    pinout_h = root / "firmware_esp32" / "include" / "pinout.h"
    wiring_md = root / "docs" / "wiring_architecture.md"
    if not (pinout_h.exists() and wiring_md.exists()):
        return errors

    src = _read_text(pinout_h)
    wiring_text = _read_text(wiring_md)

    pins = re.findall(r"constexpr\s+uint8_t\s+(PIN_[A-Z0-9_]+)\s*=\s*(\d+)\s*;", src)
    if not pins:
        errors.append("[PINOUT] Không đọc được hằng PIN_* trong firmware_esp32/include/pinout.h.")
    seen: dict[int, str] = {}
    for name, num_str in pins:
        gpio = int(num_str)
        if gpio in FORBIDDEN_GPIOS:
            errors.append(f"[PINOUT] {name} dùng chân bị cấm/dành riêng GPIO{gpio}.")
        if gpio in seen:
            errors.append(f"[PINOUT] Trùng GPIO{gpio} giữa {seen[gpio]} và {name}.")
        seen[gpio] = name
        if f"GPIO{gpio}" not in wiring_text:
            errors.append(f"[PINOUT] {name}=GPIO{gpio} không xuất hiện trong docs/wiring_architecture.md.")

    def _expect_num(pattern: str, expected: float, label: str, op: str = "==") -> None:
        m = re.search(pattern, src)
        if not m:
            errors.append(f"[SAFETY] Không tìm thấy {label} trong pinout.h.")
            return
        val = float(m.group(1))
        ok = abs(val - expected) < 1e-6 if op == "==" else (val <= expected + 1e-9)
        if not ok:
            errors.append(f"[SAFETY] {label}={val} không đạt điều kiện {op} {expected}.")

    _expect_num(r"I2C0_FREQ_HZ\s*=\s*(\d+)UL", 100000.0, "I2C0_FREQ_HZ")
    _expect_num(r"MAX_DRIVE_PWM_RATIO\s*=\s*([0-9.]+)f", 0.80, "MAX_DRIVE_PWM_RATIO", op="<=")
    _expect_num(r"DIFF_CURVE_RATIO\s*=\s*([0-9.]+)f", 1.520, "DIFF_CURVE_RATIO")
    _expect_num(r"MATCH_CUTOFF_SEC\s*=\s*(\d+)", 230.0, "MATCH_CUTOFF_SEC")
    _expect_num(r"NUM_TREES\s*=\s*(\d+)", 3.0, "NUM_TREES")
    _expect_num(r"L_STRAIGHT_MM\s*=\s*(\d+)", 2400.0, "L_STRAIGHT_MM")
    return errors


def check_uart_protocol(root: Path = REPO_ROOT) -> list[str]:
    errors: list[str] = []
    uart_h = root / "firmware_esp32" / "include" / "uart_protocol.h"
    uart_py = root / "vision_rpi" / "uart_health.py"
    uart_md = root / "docs" / "uart_protocol.md"
    if not (uart_h.exists() and uart_py.exists() and uart_md.exists()):
        return errors

    h_src = _read_text(uart_h)
    py_src = _read_text(uart_py)
    md_src = _read_text(uart_md)

    enum_h = re.search(r"enum\s+MsgType\s*:\s*uint8_t\s*\{([^}]+)\}", h_src, re.S)
    if not enum_h:
        return ["[UART] Không tìm thấy enum MsgType trong uart_protocol.h."]
    h_msgs = {
        name: int(val, 16)
        for name, val in re.findall(r"((?:MSG|CMD)_[A-Z0-9_]+)\s*=\s*(0x[0-9A-Fa-f]+)", enum_h.group(1))
    }

    enum_py = re.search(r"class\s+MsgType\s*\(IntEnum\):(.+?)(?=\n\nclass\s|\n\ndef\s)", py_src, re.S)
    if not enum_py:
        return ["[UART] Không tìm thấy class MsgType trong uart_health.py."]
    py_msgs = {
        name: int(val, 16)
        for name, val in re.findall(r"((?:MSG|CMD)_[A-Z0-9_]+)\s*=\s*(0x[0-9A-Fa-f]+)", enum_py.group(1))
    }

    if h_msgs != py_msgs:
        errors.append(f"[UART] Lệch MsgType giữa C++ và Python:\n  C++={h_msgs}\n  Py ={py_msgs}")

    for name, code in h_msgs.items():
        hex_str = f"0x{code:02X}"
        if name not in md_src or hex_str.lower() not in md_src.lower():
            errors.append(f"[UART] docs/uart_protocol.md thiếu {name} ({hex_str}).")
    return errors


def check_kinematics_and_soft_limits(root: Path = REPO_ROOT) -> list[str]:
    errors: list[str] = []
    arm_h = root / "firmware_esp32" / "include" / "arm_actuators.h"
    vcfg_py = root / "vision_rpi" / "vision_config.py"
    arena_md = root / "docs" / "arena_specs.md"
    if not (arm_h.exists() and vcfg_py.exists()):
        return errors

    h_src = _read_text(arm_h)
    py_src = _read_text(vcfg_py)

    def _get_h(name: str) -> float:
        m = re.search(rf"constexpr\s+float\s+{name}\s*=\s*([\-0-9.]+)f?\s*;", h_src)
        if not m:
            errors.append(f"[KIN] Thiếu {name} trong arm_actuators.h.")
            return math.nan
        return float(m.group(1))

    def _get_py_num(name: str) -> float:
        m = re.search(rf"^{name}\s*:\s*\w+\s*=\s*([\-0-9.]+)", py_src, re.M)
        if not m:
            errors.append(f"[KIN] Thiếu {name} trong vision_config.py.")
            return math.nan
        return float(m.group(1))

    def _get_py_pair(name: str) -> tuple[float, float]:
        m = re.search(rf"^{name}\s*:\s*tuple\[[^\]]+\]\s*=\s*\(\s*([\-0-9.]+)\s*,\s*([\-0-9.]+)\s*\)", py_src, re.M)
        if not m:
            errors.append(f"[KIN] Thiếu tuple {name} trong vision_config.py.")
            return (math.nan, math.nan)
        return (float(m.group(1)), float(m.group(2)))

    pairs = [
        ("ARM_DH_L1_MM", _get_h("ARM_DH_L1_MM"), _get_py_num("ARM_DH_L1_MM")),
        ("ARM_DH_L2_MM", _get_h("ARM_DH_L2_MM"), _get_py_num("ARM_DH_L2_MM")),
        ("ARM_L1_MM", _get_h("ARM_L1_MM"), _get_py_num("ARM_L1_MM")),
        ("ARM_L2_MM", _get_h("ARM_L2_MM"), _get_py_num("ARM_L2_MM")),
        ("ARM_DH_L5_MM", _get_h("ARM_DH_L5_MM"), _get_py_num("ARM_DH_L5_MM")),
        ("ARM_L_GRIP_MM", _get_h("ARM_L_GRIP_MM"), _get_py_num("ARM_L_GRIP_MM")),
        ("ARM_RW_MAX_MM", _get_h("ARM_RW_MAX_MM"), _get_py_num("ARM_RW_MAX_MM")),
        ("ARM_DW_MIN_MM", _get_h("ARM_DW_MIN_MM"), _get_py_num("ARM_DW_MIN_MM")),
        ("ARM_RW_MIN_MM", _get_h("ARM_RW_MIN_MM"), _get_py_num("ARM_RW_MIN_MM")),
        ("ARM_LIFT_Z_MM", _get_h("ARM_LIFT_Z_MM"), _get_py_num("ARM_LIFT_Z_MM")),
    ]
    for label, hv, pv in pairs:
        if not (math.isnan(hv) or math.isnan(pv)) and abs(hv - pv) > 1e-4:
            errors.append(f"[KIN] Lệch {label}: arm_actuators.h={hv} vs vision_config.py={pv}.")

    pinout_h = root / "firmware_esp32" / "include" / "pinout.h"
    if pinout_h.exists():
        p_src = _read_text(pinout_h)
        m_hb = re.search(r"constexpr\s+float\s+HOME_BASE_DEG\s*=\s*([\-0-9.]+)f?\s*;", p_src)
        py_hb = _get_py_num("HOME_BASE_DEG")
        if not m_hb:
            errors.append("[HOMING] Thiếu HOME_BASE_DEG trong pinout.h.")
        elif not math.isnan(py_hb) and abs(float(m_hb.group(1)) - py_hb) > 1e-4:
            errors.append(f"[HOMING] Lệch HOME_BASE_DEG: pinout.h={m_hb.group(1)} vs vision_config.py={py_hb}.")

    base_lim = _get_py_pair("ARM_THETA_BASE_LIM")
    sh_lim = _get_py_pair("ARM_THETA_SH_LIM")
    el_lim = _get_py_pair("ARM_THETA_FA_LIM")
    eli_lim = _get_py_pair("ARM_ELBOW_INTERIOR_LIM")

    lim_checks = [
        ("BASE_MIN", _get_h("BASE_SOFT_MIN_DEG"), base_lim[0]),
        ("BASE_MAX", _get_h("BASE_SOFT_MAX_DEG"), base_lim[1]),
        ("SHLD_MIN", _get_h("SHLD_SOFT_MIN_DEG"), sh_lim[0]),
        ("SHLD_MAX", _get_h("SHLD_SOFT_MAX_DEG"), sh_lim[1]),
        ("ELBW_MIN", _get_h("ELBW_SOFT_MIN_DEG"), el_lim[0]),
        ("ELBW_MAX", _get_h("ELBW_SOFT_MAX_DEG"), el_lim[1]),
        ("ELBW_INT_MIN", _get_h("ELBW_INTERIOR_MIN_DEG"), eli_lim[0]),
        ("ELBW_INT_MAX", _get_h("ELBW_INTERIOR_MAX_DEG"), eli_lim[1]),
    ]
    for label, hv, pv in lim_checks:
        if not (math.isnan(hv) or math.isnan(pv)) and abs(hv - pv) > 1e-4:
            errors.append(f"[SOFT_LIMIT] Lệch {label}: arm_actuators.h={hv} vs vision_config.py={pv}.")

    sf_b = _get_h("SAFE_FOLD_BASE_DEG")
    sf_s = _get_h("SAFE_FOLD_SHLD_DEG")
    sf_e = _get_h("SAFE_FOLD_ELBW_DEG")
    for label, hv, pv in (
        ("SAFE_FOLD_BASE_DEG", sf_b, _get_py_num("SAFE_FOLD_BASE_DEG")),
        ("SAFE_FOLD_SHLD_DEG", sf_s, _get_py_num("SAFE_FOLD_SHLD_DEG")),
        ("SAFE_FOLD_ELBW_DEG", sf_e, _get_py_num("SAFE_FOLD_ELBW_DEG")),
    ):
        if not (math.isnan(hv) or math.isnan(pv)) and abs(hv - pv) > 1e-4:
            errors.append(f"[SOFT_LIMIT] Lệch {label}: arm_actuators.h={hv} vs vision_config.py={pv}.")
    eli_min = _get_h("ELBW_INTERIOR_MIN_DEG")
    eli_max = _get_h("ELBW_INTERIOR_MAX_DEG")
    if not any(math.isnan(v) for v in (sf_b, sf_s, sf_e, eli_min, eli_max)):
        sf_inter = _elbow_interior_deg(sf_s, sf_e)
        if not (eli_min <= sf_inter <= eli_max):
            errors.append(
                f"[SOFT_LIMIT] SAFE_FOLD ({sf_b}, {sf_s}, {sf_e}) có góc khuỷu trong "
                f"{sf_inter:.1f}° ngoài [{eli_min}, {eli_max}]°."
            )

    if arena_md.exists():
        arena_text = _read_text(arena_md)
        if "80{,}0" not in arena_text and "80,0 mm" not in arena_text:
            errors.append("[ARENA] docs/arena_specs.md chưa cập nhật dây cung gờ bánh v2 c = 80,0 mm.")
    return errors


def check_docs_and_config_parity(root: Path = REPO_ROOT) -> list[str]:
    errors: list[str] = []
    vcfg_py = root / "vision_rpi" / "vision_config.py"
    if vcfg_py.exists():
        py_src = _read_text(vcfg_py)
        for const, expected in (
            ("TREE_ARUCO_SIZE_MM", "75.0"),
            ("FRUIT_ARUCO_SIZE_MM", "14.0"),
            ("FRUIT_ARUCO_PLAQUE_OUTER_MM", "16.0"),
            ("ARUCO_ADAPTIVE_THRESH_MAX", "43"),
            ("ARUCO_STEREO_DEPTH_VERIFY_TOL_MM", "90.0"),
            ("TREE_MARKER_ID_MIN", "1"),
            ("TREE_MARKER_ID_MAX", "6"),
            ("FRUIT_MARKER_ID_MIN", "10"),
            ("FRUIT_MARKER_ID_MAX", "99"),
            ("TREE_CAMERA_FPS", "30"),
            ("NUM_TREES", "3"),
            ("L_STRAIGHT_MM", "2400.0"),
            ("MATCH_CUTOFF_SEC", "230"),
            ("MATCH_DURATION_SEC", "300"),
        ):
            m = re.search(rf"^{const}\s*:\s*\w+\s*=\s*([0-9.]+)", py_src, re.M)
            if not m:
                errors.append(f"[VISION_CFG] Thiếu hằng {const} trong vision_rpi/vision_config.py.")
            elif float(m.group(1)) != float(expected):
                errors.append(f"[VISION_CFG] {const}={m.group(1)}, kỳ vọng {expected}.")

        m_dict = re.search(r'^ARUCO_DICT_NAME\s*:\s*str\s*=\s*"([^"]+)"', py_src, re.M)
        if not m_dict or m_dict.group(1) != "DICT_4X4_100":
            errors.append(
                f"[VISION_CFG] ARUCO_DICT_NAME={m_dict.group(1) if m_dict else None}, kỳ vọng 'DICT_4X4_100'."
            )

        m_still = re.search(
            r"^STILL_RESOLUTION\s*:\s*tuple\[[^\]]+\]\s*=\s*\(\s*(\d+)\s*,\s*(\d+)\s*\)",
            py_src,
            re.M,
        )
        if not m_still or (int(m_still.group(1)), int(m_still.group(2))) != (1920, 1080):
            errors.append(
                f"[VISION_CFG] STILL_RESOLUTION={m_still.groups() if m_still else None}, kỳ vọng (1920, 1080)."
            )

    stale_patterns = [
        (r"I2C0\s+400\s*kHz", "chuỗi cũ 'I2C0 400 kHz' (đã chốt 100 kHz)"),
        (r"Octal\s+PSRAM\s+8MB", "chuỗi cũ 'Octal PSRAM 8MB' (N8R2 dùng 2MB Quad PSRAM)"),
        (r"640[×x]480\s*@\s*60(?:–90|-90)?fps", "chuỗi cũ OV5647 '640×480 @ 60fps' (đã chốt 30fps)"),
        (r"\bthha\.local\b", "tên miền cũ 'thha.local' (đã đổi sang 'rpi-harvester.local')"),
        (r"35\s*[×x]\s*35\s*mm", "kích thước mã cũ '35×35 mm' (đã chốt ArUco 15×15 mm trái & 75×75 mm cây)"),
    ]
    scan_files = [
        root / "AGENTS.md",
        root / "PROJECT_CONTEXT.md",
        root / "docs" / "arena_specs.md",
        root / "docs" / "contest_rules.md",
        root / "docs" / "vision_aruco_specs.md",
        root / "docs" / "bom.md",
        root / "docs" / "bom.csv",
        root / "docs" / "uart_protocol.md",
        root / "docs" / "wiring_architecture.md",
        root / "docs" / "wiring_tinkercad.html",
        root / "firmware_esp32" / "include" / "pinout.h",
        root / "firmware_esp32" / "include" / "uart_protocol.h",
        root / "firmware_esp32" / "README.md",
        root / "firmware_esp32" / "upload_ota.ps1",
        root / "vision_rpi" / "README.md",
        root / "vision_rpi" / "push_github.ps1",
        root / "vision_rpi" / "camera_stream.py",
        root / "vision_rpi" / "tree_aruco_camera.py",
        root / "vision_rpi" / "aruco_detector.py",
        root / "vision_rpi" / "aruco_cli.py",
        root / "vision_rpi" / "dashboard.html",
        root / ".agents" / "agents" / "project-admin.md",
        root / ".agents" / "agents" / "rpi-vision-fsm.md",
        root / ".agents" / "agents" / "robotics-architect.md",
        root / ".agents" / "agents" / "cad-inventor.md",
    ]
    for path in scan_files:
        if not path.exists():
            continue
        text = _read_text(path)
        for pat, desc in stale_patterns:
            if re.search(pat, text, re.I):
                errors.append(f"[STALE] {path.relative_to(root)} chứa {desc}.")

    # Kiểm tra chống lọt QR / AprilTag / pyzbar trong mã nguồn vận hành
    legacy_vision_re = re.compile(
        r"apriltag|dict_apriltag|pyzbar|zbar|video_feed_qr|/api/qr|/api/apriltags|qr_camera|qr_test_tool|parse_qr_tree_id|decode_qr_codes|drive_slow_qr|vf_cam_qr|cam_qr_",
        re.I,
    )
    for rel_dir in ("vision_rpi", "firmware_esp32/include", "firmware_esp32/src"):
        target = root / rel_dir
        if not target.exists():
            continue
        for fpath in target.rglob("*"):
            if not fpath.is_file():
                continue
            if "__pycache__" in fpath.parts or ".pio" in fpath.parts:
                continue
            if fpath.suffix.lower() not in {".py", ".html", ".sh", ".h", ".cpp", ".md"}:
                continue
            if fpath.name == "README.md":
                continue
            txt = _read_text(fpath)
            m_leg = legacy_vision_re.search(txt)
            if m_leg:
                errors.append(f"[LEGACY_VISION] {fpath.relative_to(root)} vẫn chứa '{m_leg.group(0)}'.")
    return errors


def check_format_and_scripts(root: Path = REPO_ROOT) -> list[str]:
    errors: list[str] = []
    checklist = root / "docs" / "wiring_checklist.txt"
    if checklist.exists():
        for idx, line in enumerate(_read_text(checklist).splitlines(), start=1):
            if len(line) > 100:
                errors.append(f"[FORMAT] docs/wiring_checklist.txt dòng {idx} dài {len(line)} > 100 ký tự.")

    setup_sh = root / "vision_rpi" / "setup_github_rpi.sh"
    if setup_sh.exists():
        sh_text = _read_text(setup_sh)
        if re.search(r"sparse-checkout\s+set\s+[^\n]*docs/uart_protocol\.md", sh_text):
            errors.append("[SCRIPT] setup_github_rpi.sh truyền file path vào sparse-checkout --cone.")

    for sh_name in ("sync_github.sh", "setup_github_rpi.sh", "setup_rpi.sh", "setup_wifi_rpi.sh"):
        sh_path = root / "vision_rpi" / sh_name
        if sh_path.exists():
            raw = sh_path.read_bytes()
            if b"\r\n" in raw:
                errors.append(f"[EOL] vision_rpi/{sh_name} chứa CRLF (phải dùng LF).")
    return errors


def run_all_checks(root: Path = REPO_ROOT) -> list[str]:
    errors: list[str] = []
    for fn in (
        check_bom,
        check_pinout_and_safety,
        check_uart_protocol,
        check_kinematics_and_soft_limits,
        check_docs_and_config_parity,
        check_format_and_scripts,
    ):
        errors.extend(fn(root))
    return errors


def main() -> int:
    errors = run_all_checks(REPO_ROOT)
    if errors:
        print(f"[SYNC-AUDIT] FAIL ({len(errors)} lỗi):")
        for err in errors:
            print(f"  - {err}")
        return 1
    print("[SYNC-AUDIT] PASS — BOM, Pinout, UART1, FK/IK & Soft Limit, Camera/Config và scripts đồng bộ 100%.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
