"""Unit test kiểm tra đồng bộ chéo toàn dự án (`scripts/verify_project_sync.py`).

Trên bản sparse-checkout RPi (không có `firmware_esp32/`), các kiểm tra phụ thuộc
firmware sẽ tự động bỏ qua. Trên PC (full repo), toàn bộ 6 nhóm được kiểm tra đầy đủ.
"""

from __future__ import annotations

import importlib.util
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SYNC_SCRIPT = REPO_ROOT / "scripts" / "verify_project_sync.py"


def _load_sync_module():
    spec = importlib.util.spec_from_file_location("verify_project_sync", SYNC_SCRIPT)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@unittest.skipUnless(SYNC_SCRIPT.exists(), "Bản sparse-checkout không có scripts/verify_project_sync.py")
class TestProjectSync(unittest.TestCase):
    """Kiểm tra đồng bộ chéo tự động giữa docs/, firmware_esp32/ và vision_rpi/."""

    def setUp(self) -> None:
        self.mod = _load_sync_module()

    def test_bom_consistency(self) -> None:
        self.assertEqual(self.mod.check_bom(REPO_ROOT), [])

    @unittest.skipUnless(
        (REPO_ROOT / "firmware_esp32" / "include" / "pinout.h").exists(),
        "Không có firmware_esp32/ trên môi trường hiện tại",
    )
    def test_pinout_and_safety(self) -> None:
        self.assertEqual(self.mod.check_pinout_and_safety(REPO_ROOT), [])

    @unittest.skipUnless(
        (REPO_ROOT / "firmware_esp32" / "include" / "uart_protocol.h").exists(),
        "Không có firmware_esp32/ trên môi trường hiện tại",
    )
    def test_uart_protocol_parity(self) -> None:
        self.assertEqual(self.mod.check_uart_protocol(REPO_ROOT), [])

    @unittest.skipUnless(
        (REPO_ROOT / "firmware_esp32" / "include" / "arm_actuators.h").exists(),
        "Không có firmware_esp32/ trên môi trường hiện tại",
    )
    def test_kinematics_and_soft_limits(self) -> None:
        self.assertEqual(self.mod.check_kinematics_and_soft_limits(REPO_ROOT), [])

    def test_docs_and_config_parity(self) -> None:
        self.assertEqual(self.mod.check_docs_and_config_parity(REPO_ROOT), [])

    def test_format_and_scripts(self) -> None:
        self.assertEqual(self.mod.check_format_and_scripts(REPO_ROOT), [])


if __name__ == "__main__":
    unittest.main()
