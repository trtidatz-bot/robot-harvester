"""Máy trạng thái trung tâm Look-then-Move cho Robot Harvester (`vision_rpi/fsm_harvest.py`).

Tuân thủ 100% thiết kế đã chốt qua 2 vòng phản biện liên phân hệ:
- `STANDBY` (mở API Dashboard, cho phép Homing sẵn trong 3 phút chuẩn bị `POST /api/arm/home`).
- `INIT_POSE`: Nếu cờ `ARM_HOMED == 1` → về `SAFE_FOLD (-85°, 100°, -40°)` rồi `CRUISE` luôn
  (tiết kiệm ~8s); nếu `ARM_HOMED == 0` → chạy `0x43 CMD_ARM_HOME(HOME_ALL_AND_FOLD)`.
- `CRUISE`: Bám ray bằng PID, lắng nghe Cam 2 (`TREE_MARKER_TO_INDEX`) kèm debounce odometry `500 mm`.
- `STOP_AT_TREE`: Phanh xe, hạ Cam 2 xuống `low_power_mode(True, 1.0)` (giữ `CamStatus.OK`),
  khóa Cam 1 `1920×1080` trọn pha cây (0 UVC thrashing), nhích optional `TREE_TAG_TO_STOP1_MM`.
- `VISION_IK`: Đảm bảo tay ở `SCAN_PARK_POSE_DEG (-85°)`, chạy `scan_three_point_stereo()`
  (Smart Burst + Pipelining nền) đưa `ARM_ORIGIN (+125 mm)` ngang tâm cây tại điểm dừng #3.
- `PICK_DEPOSIT`: Duyệt mục tiêu theo thứ tự cứng (`in_workspace & detach_reachable -> DƯỚI -> TRÊN -> NGOÀI -> TRONG`),
  chặn `X <= 780 mm`, `Pre-Approach` standoff `[70, 55, 40 mm]`, mở hẹp Clamshell `60°`, tách 2 nhịp
  nếu `|Δbase| > 45°`, `0x44 CMD_ARM_LINEAR(+standoff, 0, 70 mm/s)`, `CLOSE_SOFT_RELAX (105°)`,
  kéo xiên `(-ΔR, -ΔZ)` (fallback `(-35, -25)` / `(-40, 0)` hoặc `hook_lift_z`), rút `TRANSIT` giữ Base,
  thả vào `DEPOSIT_POSE_DEG` tham số hóa (chờ chốt CAD thùng chứa), `quick_verify_fruit_present`
  retry tối đa 1 lần khi `elapsed < 205s`.
- Cutoff 2 tầng: `220s` soft (không bắt đầu cây/trái mới) / `230s` hard:
  - Đang kẹp trái đã đóng (`grasped_in_hand=True`) → cấp `GRACE_FINISH_PICK_S = 6.0s` hoàn tất tách & thả.
  - Quá grace hoặc pha khác → `SAFE_ABORT_RETRACT` (`STOP_ARM_ONLY` → `OPEN` → `LINEAR(-80, 0)` fallback `-40` → `SAFE_FOLD(-85°)`).
- `PRE_DELIVERY_REHOME` → `DELIVER` (tham số hóa `BIN_PICK_POSES_DEG` / `TUBE_DROP_POSE_DEG`) → dừng cứng `297s`.

Thiết kế hỗ trợ dependency injection (`robot_io`) để kiểm thử 100% nhánh bằng unit test offline.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Optional, Protocol, Sequence

import numpy as np

from fruit_scan_pipeline import (
    FruitScanPipeline,
    ScannedFruit3D,
    quick_verify_fruit_present,
)
from uart_health import (
    ArmHomeAction,
    DriveFlags,
    DriveMode,
    FsmState,
    GripperAction,
    StepDonePayload,
    StopReason,
)
from vision_config import (
    ARM_LIFT_Z_MM,
    ARM_MAX_X_ROBOT_MM,
    ARM_ORIGIN_ROBOT_MM,
    BIN_PICK_POSES_DEG,
    CAM_DEFAULT_PORTRAIT_ROTATION,
    DEPOSIT_POSE_DEG,
    DETACH_MODE,
    GRACE_FINISH_PICK_S,
    GRIP_APPROACH_DEG,
    GRIP_CLOSE_CLAMSHELL_DEG,
    GRIP_DROP_OPEN_DEG,
    MATCH_CUTOFF_SEC,
    MATCH_DURATION_SEC,
    MATCH_HARD_FINISH_SEC,
    MATCH_SOFT_CUTOFF_SEC,
    MAX_TIME_PER_TREE_S,
    NUM_TREES,
    SAFE_FOLD_BASE_DEG,
    SAFE_FOLD_ELBW_DEG,
    SAFE_FOLD_SHLD_DEG,
    SCAN_PARK_POSE_DEG,
    TRANSIT_RETRACT_ELBW_DEG,
    TRANSIT_RETRACT_SHLD_DEG,
    TREE_MARKER_TO_INDEX,
    TREE_REVISIT_COOLDOWN_MM,
    TREE_STOP_FINAL_OFFSET_MM,
    TREE_TAG_TO_STOP1_MM,
    TUBE_DROP_POSE_DEG,
    parse_tree_marker_to_index,
    rotate_frame,
    solve_arm_ik_mk2,
    validate_arm_joint_angles,
)


class HarvestIoAdapter(Protocol):
    """Giao diện phần cứng/mock giúp tách hoàn toàn FSM khỏi I/O thật để unit test."""

    def get_match_state(self) -> tuple[bool, float]:
        """Trả `(match_active, elapsed_s)`."""

    def get_arm_flags(self) -> tuple[bool, bool, tuple[float, float, float]]:
        """Trả `(arm_busy, arm_homed, (base_deg, sh_deg, el_deg))`."""

    def get_odometry_mm(self) -> float:
        """Quãng đường tích lũy trung bình 2 bánh (mm)."""

    def get_tree_marker_id(self) -> int:
        """ID thẻ ArUco cây mới nhất từ Cam 2 (`0` nếu chưa có)."""

    def set_cam2_low_power(self, enabled: bool, hz: float = 1.0) -> None: ...

    def lock_cam1_still_1080(self) -> bool: ...

    def unlock_cam1_preview_640(self) -> None: ...

    def capture_cam1_burst(self, n_frames: int, interval_s: float) -> list[np.ndarray]: ...

    def drive_cruise(self, speed_mm_s: int = 250) -> bool: ...

    def drive_stop(self) -> bool: ...

    def drive_step_forward(self, dist_mm: int, speed_mm_s: int = 100) -> Optional[StepDonePayload]: ...

    def stop_arm_only(self) -> bool: ...

    def arm_home(self, action: int) -> bool: ...

    def arm_move(self, base_deg: float, sh_deg: float, el_deg: float, speed_pct: int = 60) -> bool: ...

    def arm_linear(self, delta_r_mm: float, delta_z_mm: float, speed_mm_s: int = 80, step_mm: int = 4) -> bool: ...

    def gripper(self, action: int, angle_deg: int = 0) -> bool: ...


@dataclass
class HarvestFsmConfig:
    """Tham số cấu hình FSM (dễ điều chỉnh thực địa hoặc thay thế khi chốt CAD thùng chứa)."""

    num_trees: int = NUM_TREES
    tree_marker_to_index: dict[int, int] = field(default_factory=lambda: dict(TREE_MARKER_TO_INDEX))
    tree_stop_final_offset_mm: float = TREE_STOP_FINAL_OFFSET_MM
    tree_tag_to_stop1_mm: float = TREE_TAG_TO_STOP1_MM
    tree_revisit_cooldown_mm: float = TREE_REVISIT_COOLDOWN_MM
    cruise_speed_mm_s: int = 250
    soft_cutoff_s: float = float(MATCH_SOFT_CUTOFF_SEC)
    hard_cutoff_s: float = float(MATCH_CUTOFF_SEC)
    hard_finish_s: float = float(MATCH_HARD_FINISH_SEC)
    match_duration_s: float = float(MATCH_DURATION_SEC)
    grace_finish_pick_s: float = float(GRACE_FINISH_PICK_S)
    max_time_per_tree_s: float = float(MAX_TIME_PER_TREE_S)
    arm_max_x_robot_mm: float = float(ARM_MAX_X_ROBOT_MM)
    standoff_candidates_mm: tuple[float, ...] = (70.0, 55.0, 40.0)
    grip_approach_deg: int = GRIP_APPROACH_DEG
    grip_drop_open_deg: int = GRIP_DROP_OPEN_DEG
    grip_close_deg: int = GRIP_CLOSE_CLAMSHELL_DEG
    detach_mode: str = DETACH_MODE
    scan_park_pose_deg: tuple[float, float, float] = SCAN_PARK_POSE_DEG
    deposit_pose_deg: tuple[float, float, float] = DEPOSIT_POSE_DEG
    bin_pick_poses_deg: tuple[tuple[float, float, float], ...] = BIN_PICK_POSES_DEG
    tube_drop_pose_deg: tuple[float, float, float] = TUBE_DROP_POSE_DEG
    quick_verify_cutoff_s: float = 205.0
    max_pick_retries: int = 1
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM


def compute_pre_approach_robot_mm(
    aim_robot_mm: Sequence[float],
    arm_origin_robot_mm: Sequence[float],
    standoff_mm: float,
) -> np.ndarray:
    """Tính điểm `Pre-Approach` lùi `standoff_mm` dọc đúng phương khóa Base `theta_base` (khớp D-H có `l5=100 mm`)."""
    p = np.asarray(aim_robot_mm, dtype=np.float64).reshape(3)
    o = np.asarray(arm_origin_robot_mm, dtype=np.float64).reshape(3)
    origin_tuple = (float(o[0]), float(o[1]), float(o[2]))
    ik = solve_arm_ik_mk2(p, arm_origin_robot_mm=origin_tuple)
    if ik.reachable:
        tb_rad = math.radians(ik.theta_base_deg)
        return np.array(
            [p[0] - math.cos(tb_rad) * float(standoff_mm), p[1] - math.sin(tb_rad) * float(standoff_mm), p[2]],
            dtype=np.float64,
        )
    # Fallback theo hướng tâm khi điểm nằm ngoài miền IK
    dx = p[0] - o[0]
    dy = p[1] - o[1]
    r_xy = math.hypot(dx, dy)
    if r_xy < 1e-3:
        return p.copy()
    ux = dx / r_xy
    uy = dy / r_xy
    r_pre = max(120.0, r_xy - float(standoff_mm))
    return np.array([o[0] + ux * r_pre, o[1] + uy * r_pre, p[2]], dtype=np.float64)


class HarvestFsmController:
    """Bộ điều phối FSM trung tâm `Look-then-Move` (chạy thread daemon hoặc từng bước trong test)."""

    def __init__(
        self,
        io: HarvestIoAdapter,
        pipeline: FruitScanPipeline,
        config: Optional[HarvestFsmConfig] = None,
        *,
        clock_fn: Callable[[], float] = time.monotonic,
        sleep_fn: Callable[[float], None] = time.sleep,
        on_state_change: Optional[Callable[[FsmState], None]] = None,
    ) -> None:
        self.io = io
        self.pipeline = pipeline
        self.cfg = config if config is not None else HarvestFsmConfig()
        self._clock = clock_fn
        self._sleep = sleep_fn
        self._on_state_change = on_state_change

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._state: FsmState = FsmState.READY
        self._match_start_mono: Optional[float] = None
        self._last_error: Optional[str] = None
        self._trees_visited: dict[int, float] = {}  # tree_idx -> odometry_mm lúc thăm gần nhất
        self._picked_count: int = 0
        self._delivered_count: int = 0
        self._last_tree_id: int = 0
        self._grasped_in_hand: bool = False
        self._last_action_desc: str = "STANDBY"
        self._last_abort_reason: Optional[str] = None
        self._deposit_strategy: Optional[Callable[[], bool]] = None
        self._unload_strategy: Optional[Callable[[int], bool]] = None

        if config is None and hasattr(self.pipeline, "get_camera_pose"):
            try:
                self.update_tree_config(self.pipeline.get_camera_pose())
            except Exception:
                pass

    def update_tree_config(self, pose_cfg: dict[str, Any]) -> None:
        """Cập nhật nóng thông số căn dừng mã cây (`tree_tag_to_stop1_mm`, `tree_stop_final_offset_mm`, mapping ID)."""
        if not isinstance(pose_cfg, dict):
            return
        with self._lock:
            if "tree_tag_to_stop1_mm" in pose_cfg and pose_cfg["tree_tag_to_stop1_mm"] is not None:
                self.cfg.tree_tag_to_stop1_mm = float(pose_cfg["tree_tag_to_stop1_mm"])
            if "tree_stop_final_offset_mm" in pose_cfg and pose_cfg["tree_stop_final_offset_mm"] is not None:
                self.cfg.tree_stop_final_offset_mm = float(pose_cfg["tree_stop_final_offset_mm"])
            if "tree_marker_to_index" in pose_cfg and pose_cfg["tree_marker_to_index"] is not None:
                self.cfg.tree_marker_to_index = parse_tree_marker_to_index(pose_cfg["tree_marker_to_index"])
            if (
                pose_cfg.get("scan_park_base_deg") is not None
                and pose_cfg.get("scan_park_shld_deg") is not None
                and pose_cfg.get("scan_park_elbw_deg") is not None
            ):
                sp_b = float(pose_cfg["scan_park_base_deg"])
                sp_s = float(pose_cfg["scan_park_shld_deg"])
                sp_e = float(pose_cfg["scan_park_elbw_deg"])
                ok_sp, _inter, _reason = validate_arm_joint_angles(sp_b, sp_s, sp_e)
                if ok_sp:
                    self.cfg.scan_park_pose_deg = (sp_b, sp_s, sp_e)

    def set_deposit_strategy(self, fn: Callable[[], bool]) -> None:
        """Gắn hàm thả trái vào thùng tùy biến sau khi chốt CAD thùng chứa."""
        self._deposit_strategy = fn

    def set_unload_strategy(self, fn: Callable[[int], bool]) -> None:
        """Gắn hàm dỡ trái từ thùng vào ống Ø250 mm tùy biến sau khi chốt CAD thùng chứa."""
        self._unload_strategy = fn

    def _set_state(self, state: FsmState, desc: str = "") -> None:
        with self._lock:
            changed = state != self._state
            self._state = state
            if desc:
                self._last_action_desc = desc
        if changed and self._on_state_change is not None:
            try:
                self._on_state_change(state)
            except Exception:
                pass

    def get_fsm_state(self) -> FsmState:
        with self._lock:
            return self._state

    def get_elapsed_s(self) -> float:
        match_active, esp_elapsed = self.io.get_match_state()
        rpi_elapsed = 0.0
        with self._lock:
            if match_active and self._match_start_mono is None:
                self._match_start_mono = self._clock()
            elif not match_active:
                self._match_start_mono = None
            if self._match_start_mono is not None:
                rpi_elapsed = max(0.0, self._clock() - self._match_start_mono)
        return max(float(esp_elapsed), rpi_elapsed)

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            state = self._state
            return {
                "fsm_state": state.name,
                "fsm_state_code": int(state),
                "elapsed_s": round(self.get_elapsed_s(), 2),
                "soft_cutoff_s": self.cfg.soft_cutoff_s,
                "hard_cutoff_s": self.cfg.hard_cutoff_s,
                "hard_finish_s": self.cfg.hard_finish_s,
                "picked_count": self._picked_count,
                "delivered_count": self._delivered_count,
                "trees_visited": sorted(self._trees_visited.keys()),
                "last_tree_id": self._last_tree_id,
                "grasped_in_hand": self._grasped_in_hand,
                "detach_mode": self.cfg.detach_mode,
                "tree_tag_to_stop1_mm": round(float(self.cfg.tree_tag_to_stop1_mm), 1),
                "tree_stop_final_offset_mm": round(float(self.cfg.tree_stop_final_offset_mm), 1),
                "tree_marker_to_index": {str(k): int(v) for k, v in sorted(self.cfg.tree_marker_to_index.items())},
                "last_action": self._last_action_desc,
                "last_abort_reason": self._last_abort_reason,
                "last_error": self._last_error,
            }

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, name="harvest-fsm", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _reset_match_counters(self) -> None:
        with self._lock:
            self._match_start_mono = self._clock()
            self._trees_visited.clear()
            self._picked_count = 0
            self._delivered_count = 0
            self._last_tree_id = 0
            self._grasped_in_hand = False
            self._last_error = None
            self._last_abort_reason = None

    def _is_soft_cutoff(self) -> bool:
        return self.get_elapsed_s() >= self.cfg.soft_cutoff_s

    def _is_hard_cutoff(self) -> bool:
        return self.get_elapsed_s() >= self.cfg.hard_cutoff_s

    def _safe_move_to_pose(self, pose_deg: tuple[float, float, float], speed_pct: int = 60) -> bool:
        """Di chuyển an toàn 2 nhịp nếu `|Δbase| > 45°`: xoay Base ở tư thế co gọn trước khi vươn."""
        _, _, cur = self.io.get_arm_flags()
        cur_b = float(cur[0])
        tgt_b, tgt_s, tgt_e = float(pose_deg[0]), float(pose_deg[1]), float(pose_deg[2])
        if abs(tgt_b - cur_b) > 45.0:
            if not self.io.arm_move(cur_b, TRANSIT_RETRACT_SHLD_DEG, TRANSIT_RETRACT_ELBW_DEG, speed_pct=70):
                return False
            if not self.io.arm_move(tgt_b, TRANSIT_RETRACT_SHLD_DEG, TRANSIT_RETRACT_ELBW_DEG, speed_pct=70):
                return False
        return self.io.arm_move(tgt_b, tgt_s, tgt_e, speed_pct=speed_pct)

    def _safe_park(self) -> bool:
        return self._safe_move_to_pose(self.cfg.scan_park_pose_deg, speed_pct=70)

    def _safe_abort_retract(self, reason: str) -> None:
        """Hủy khẩn riêng cánh tay: STOP_ARM_ONLY → OPEN → kéo lùi hướng tâm → gập SAFE_FOLD(-85°)."""
        with self._lock:
            self._last_abort_reason = reason
            self._grasped_in_hand = False
        self.io.stop_arm_only()
        self.io.gripper(int(GripperAction.OPEN), self.cfg.grip_drop_open_deg)
        if not self.io.arm_linear(-80.0, 0.0, speed_mm_s=100, step_mm=4):
            self.io.arm_linear(-40.0, 0.0, speed_mm_s=100, step_mm=4)
        self._safe_park()

    def _default_deposit(self) -> bool:
        """Đưa trái từ tán cây về tư thế `DEPOSIT_POSE_DEG` tham số hóa (chờ chốt CAD thùng)."""
        _, _, cur = self.io.get_arm_flags()
        cur_b = float(cur[0])
        # Co vai/khuỷu thoát tán cây (giữ nguyên Base) trước khi xoay về thùng
        if not self.io.arm_move(cur_b, TRANSIT_RETRACT_SHLD_DEG, TRANSIT_RETRACT_ELBW_DEG, speed_pct=70):
            return False
        dep_b, dep_s, dep_e = self.cfg.deposit_pose_deg
        if not self.io.arm_move(dep_b, TRANSIT_RETRACT_SHLD_DEG, TRANSIT_RETRACT_ELBW_DEG, speed_pct=75):
            return False
        if not self.io.arm_move(dep_b, dep_s, dep_e, speed_pct=65):
            return False
        if not self.io.gripper(int(GripperAction.OPEN), self.cfg.grip_drop_open_deg):
            return False
        with self._lock:
            self._grasped_in_hand = False
            self._picked_count += 1
        return True

    def _execute_detach_move(self, target: ScannedFruit3D) -> bool:
        """Tách trái khỏi nam châm (kéo xiên `-ΔR, -ΔZ`) hoặc móc treo (`hook_lift_z`)."""
        if self.cfg.detach_mode == "hook_lift_z":
            return self.io.arm_linear(0.0, ARM_LIFT_Z_MM, speed_mm_s=60, step_mm=4)

        dr, dz = float(target.detach_vector_rz_mm[0]), float(target.detach_vector_rz_mm[1])
        candidates = [(dr, dz), (-35.0, -25.0), (-40.0, 0.0)]
        for c_dr, c_dz in candidates:
            if self.io.arm_linear(c_dr, c_dz, speed_mm_s=100, step_mm=4):
                return True
        return False

    def _pick_single_fruit(self, target: ScannedFruit3D, tree_deadline_mono: float) -> bool:
        """Chu trình hái 1 trái: Pre-Approach → LINEAR vào → CLOSE_SOFT_RELAX → Tách → Thả thùng."""
        if float(target.aim_robot_mm[0]) > self.cfg.arm_max_x_robot_mm:
            return False
        if self._clock() >= tree_deadline_mono or self._is_soft_cutoff():
            return False

        # Chọn điểm Pre-Approach hợp lệ đầu tiên trong [70, 55, 40 mm]
        standoff_used: Optional[float] = None
        ik_pre_angles: Optional[tuple[float, float, float]] = None
        for d_off in self.cfg.standoff_candidates_mm:
            p_pre = compute_pre_approach_robot_mm(target.aim_robot_mm, self.cfg.arm_origin_robot_mm, d_off)
            ik_pre = solve_arm_ik_mk2(p_pre, arm_origin_robot_mm=self.cfg.arm_origin_robot_mm)
            if ik_pre.reachable:
                standoff_used = float(d_off)
                ik_pre_angles = (ik_pre.theta_base_deg, ik_pre.theta_shoulder_deg, ik_pre.theta_forearm_deg)
                break
        if standoff_used is None or ik_pre_angles is None:
            return False

        # 1. Mở hẹp Clamshell 60° (65-75 mm) tránh gạt lá thông
        if not self.io.gripper(int(GripperAction.OPEN), self.cfg.grip_approach_deg):
            return False

        # 2. Tới Pre-Approach (tách 2 nhịp nếu |Δbase| > 45°)
        if not self._safe_move_to_pose(ik_pre_angles, speed_pct=65):
            return False
        if self._is_hard_cutoff():
            self._safe_abort_retract("hard_cutoff_before_approach")
            return False

        # 3. Tiến thẳng tuyến tính vào tâm ngắm Class-Aware (khóa Base)
        if not self.io.arm_linear(standoff_used, 0.0, speed_mm_s=70, step_mm=4):
            self._safe_abort_retract("linear_approach_rejected")
            return False
        if self._is_hard_cutoff():
            self._safe_abort_retract("hard_cutoff_before_close")
            return False

        # 4. Đóng mềm + Grip-Relax (5°)
        if not self.io.gripper(int(GripperAction.CLOSE_SOFT_RELAX), self.cfg.grip_close_deg):
            self._safe_abort_retract("grip_close_failed")
            return False
        with self._lock:
            self._grasped_in_hand = True

        # 5. Nếu chạm cutoff 230s khi ĐÃ KẸP TRÁI -> cấp GRACE_FINISH_PICK_S = 6.0s hoàn tất tách & thả
        grace_deadline = (
            self._clock() + self.cfg.grace_finish_pick_s if self._is_hard_cutoff() else None
        )

        # 6. Tách nam châm (kéo xiên -ΔR, -ΔZ)
        if not self._execute_detach_move(target):
            self._safe_abort_retract("detach_move_failed")
            return False
        if grace_deadline is not None and self._clock() > grace_deadline:
            self._safe_abort_retract("grace_expired_after_detach")
            return False

        # 7. Đưa về thùng chứa tham số hóa
        dep_ok = self._deposit_strategy() if self._deposit_strategy is not None else self._default_deposit()
        if not dep_ok:
            self._safe_abort_retract("deposit_failed")
            return False
        return True

    def _run_init_pose(self) -> bool:
        self._set_state(FsmState.BOOT, "INIT_POSE")
        _, arm_homed, _ = self.io.get_arm_flags()
        if arm_homed:
            # Đã Homing sẵn trong 3 phút chuẩn bị STANDBY -> về SAFE_FOLD (-90°) luôn, tiết kiệm ~8s
            ok = self.io.arm_home(int(ArmHomeAction.FOLD_ONLY))
            if ok:
                return True
        ok = self.io.arm_home(int(ArmHomeAction.HOME_ALL_AND_FOLD))
        if not ok:
            with self._lock:
                self._last_error = "Homing KW12-3 thất bại."
            self._set_state(FsmState.FAULT, "HOME_FAIL")
        return ok

    def _should_stop_for_tree(self, marker_id: int) -> Optional[int]:
        if marker_id <= 0:
            return None
        tree_idx = self.cfg.tree_marker_to_index.get(int(marker_id))
        if tree_idx is None:
            return None
        odom_mm = self.io.get_odometry_mm()
        last_odom = self._trees_visited.get(tree_idx)
        if last_odom is not None and abs(odom_mm - last_odom) < self.cfg.tree_revisit_cooldown_mm:
            return None
        return tree_idx

    def _handle_tree_station(self, tree_idx: int) -> None:
        tree_start_mono = self._clock()
        tree_deadline = tree_start_mono + self.cfg.max_time_per_tree_s
        self._trees_visited[tree_idx] = self.io.get_odometry_mm()
        self._last_tree_id = tree_idx

        self._set_state(FsmState.STOP_AT_TREE, f"TREE_{tree_idx}_STOP")
        self.io.drive_stop()
        self.io.set_cam2_low_power(True, hz=1.0)
        self.io.lock_cam1_still_1080()

        try:
            if self.cfg.tree_tag_to_stop1_mm >= 20.0:
                self.io.drive_step_forward(int(round(self.cfg.tree_tag_to_stop1_mm)), speed_mm_s=100)

            self._set_state(FsmState.VISION_IK, f"TREE_{tree_idx}_SCAN")
            if not self._safe_park():
                self._safe_abort_retract("park_before_scan_failed")
                return

            if self._is_hard_cutoff():
                return

            scan_res = self.pipeline.scan_three_point_stereo(
                capture_burst_fn=self.io.capture_cam1_burst,
                step_fn=lambda dist_mm: (
                    None if self._is_hard_cutoff() else self.io.drive_step_forward(dist_mm, speed_mm_s=100)
                ),
                apply_rotation=True,
                smart_burst=True,
                pipeline_inference=True,
            )
            if not scan_res.get("ok"):
                with self._lock:
                    self._last_error = str(scan_res.get("error") or "Scan Stereo lỗi.")
                return

            targets: list[ScannedFruit3D] = list(scan_res.get("targets") or [])
            pickable = [t for t in targets if t.in_workspace and t.detach_reachable]
            if not pickable:
                return

            self._set_state(FsmState.PICK_DEPOSIT, f"TREE_{tree_idx}_PICK")
            for target in pickable:
                if self._stop_event.is_set() or self._clock() >= tree_deadline or self._is_soft_cutoff():
                    break
                retries_left = int(self.cfg.max_pick_retries)
                while True:
                    ok = self._pick_single_fruit(target, tree_deadline)
                    if not ok:
                        break
                    # Quick Verify khi tay đang ở DEPOSIT_POSE (0 UVC switch vì vẫn khóa 1920×1080)
                    if retries_left <= 0 or self.get_elapsed_s() >= self.cfg.quick_verify_cutoff_s:
                        break
                    chk_frames = self.io.capture_cam1_burst(1, 0.0)
                    if not chk_frames:
                        break
                    rot = str(self.pipeline.get_camera_pose().get("portrait_rotation", CAM_DEFAULT_PORTRAIT_ROTATION))
                    chk_work = rotate_frame(chk_frames[-1], rot)
                    still_there, _ = quick_verify_fruit_present(
                        chk_work, target.bbox_last_view, target.fruit_class
                    )
                    if not still_there:
                        break
                    retries_left -= 1

            self._safe_park()
        finally:
            self.io.unlock_cam1_preview_640()
            self.io.set_cam2_low_power(False, hz=30.0)

    def _run_cutoff_return_and_deliver(self) -> None:
        self._set_state(FsmState.CUTOFF_RETURN, "CUTOFF_RETURN")
        with self._lock:
            grasped = self._grasped_in_hand
        if grasped:
            self._safe_abort_retract("cutoff_with_fruit_in_hand")
        else:
            self._safe_park()

        # Chạy thẳng về đích (giữ tham số hóa chờ chốt cảm biến/odometry vạch đích)
        self.io.drive_stop()

        # Pre-delivery Re-Home
        rem_s = self.cfg.match_duration_s - self.get_elapsed_s()
        if rem_s > 25.0:
            self.io.arm_home(int(ArmHomeAction.HOME_ALL_AND_FOLD))
        elif rem_s > 10.0:
            self.io.arm_home(int(ArmHomeAction.HOME_BASE_ONLY))

        # Giao trái (tham số hóa chờ chốt CAD thùng chứa)
        count_to_deliver = self._picked_count
        for idx in range(count_to_deliver):
            if self._stop_event.is_set() or self.get_elapsed_s() >= self.cfg.hard_finish_s:
                break
            if self._unload_strategy is not None:
                ok = self._unload_strategy(idx)
            else:
                pick_poses = self.cfg.bin_pick_poses_deg
                pick_pose = pick_poses[idx % len(pick_poses)]
                ok = (
                    self.io.gripper(int(GripperAction.OPEN), self.cfg.grip_drop_open_deg)
                    and self._safe_move_to_pose(pick_pose, speed_pct=65)
                    and self.io.gripper(int(GripperAction.CLOSE_SOFT_RELAX), self.cfg.grip_close_deg)
                    and self._safe_move_to_pose(self.cfg.tube_drop_pose_deg, speed_pct=70)
                    and self.io.gripper(int(GripperAction.OPEN), self.cfg.grip_drop_open_deg)
                )
            if ok:
                with self._lock:
                    self._delivered_count += 1

        self.io.drive_stop()
        self._safe_park()
        self._set_state(FsmState.DONE, "MATCH_DONE")

    def run_match_once(self) -> FsmState:
        """Chạy trọn 1 trận đấu từ `INIT_POSE` tới `DONE` (dùng cho cả runtime và unit test)."""
        self._reset_match_counters()
        if not self._run_init_pose():
            return self.get_fsm_state()

        self._set_state(FsmState.CRUISE, "CRUISE")
        self.io.drive_cruise(self.cfg.cruise_speed_mm_s)

        while not self._stop_event.is_set():
            match_active, _ = self.io.get_match_state()
            if not match_active:
                self.io.drive_stop()
                self._set_state(FsmState.READY, "STANDBY")
                return self.get_fsm_state()

            if self._is_soft_cutoff() or len(self._trees_visited) >= self.cfg.num_trees:
                self.io.drive_stop()
                break

            tree_id = self.io.get_tree_marker_id()
            tree_idx = self._should_stop_for_tree(tree_id)
            if tree_idx is not None:
                self._handle_tree_station(tree_idx)
                if not self._is_soft_cutoff() and len(self._trees_visited) < self.cfg.num_trees:
                    self._set_state(FsmState.CRUISE, "CRUISE_NEXT")
                    self.io.drive_cruise(self.cfg.cruise_speed_mm_s)
            else:
                self._sleep(0.05)

        self._run_cutoff_return_and_deliver()
        return self.get_fsm_state()

    def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            match_active, _ = self.io.get_match_state()
            if match_active:
                self.run_match_once()
                # Chờ nút Reset / nhả match_active trước khi sẵn sàng trận mới
                while not self._stop_event.is_set():
                    active_now, _ = self.io.get_match_state()
                    if not active_now:
                        self._set_state(FsmState.READY, "STANDBY")
                        break
                    self._sleep(0.2)
            else:
                if self._state not in (FsmState.READY, FsmState.BOOT):
                    self._set_state(FsmState.READY, "STANDBY")
                self._sleep(0.1)


class LiveUartHarvestIo:
    """Adapter nối `HarvestFsmController` với `UartHealthReporter`, Cam 1 & Cam 2 thật."""

    def __init__(
        self,
        uart_reporter: Any,
        cam1_session: Any,
        tree_worker: Any,
    ) -> None:
        self.uart = uart_reporter
        self.cam1 = cam1_session
        self.tree = tree_worker

    def get_match_state(self) -> tuple[bool, float]:
        if self.uart is None:
            return False, 0.0
        st = self.uart.get_status()
        telem = st.get("esp_telemetry") or {}
        return bool(telem.get("match_active")), float(telem.get("match_elapsed_s") or 0.0)

    def get_arm_flags(self) -> tuple[bool, bool, tuple[float, float, float]]:
        if self.uart is None:
            return False, False, (SAFE_FOLD_BASE_DEG, SAFE_FOLD_SHLD_DEG, SAFE_FOLD_ELBW_DEG)
        st = self.uart.get_status()
        odom = st.get("imu_odom") or {}
        telem = st.get("esp_telemetry") or {}
        angles = (
            float(telem.get("arm_base_deg_x10", 0)) / 10.0,
            float(telem.get("arm_sh_deg_x10", 0)) / 10.0,
            float(telem.get("arm_el_deg_x10", 0)) / 10.0,
        )
        return bool(odom.get("arm_busy")), bool(odom.get("arm_homed")), angles

    def get_odometry_mm(self) -> float:
        if self.uart is None:
            return 0.0
        odom = (self.uart.get_status().get("imu_odom") or {})
        return 0.5 * (float(odom.get("left_dist_mm", 0.0)) + float(odom.get("right_dist_mm", 0.0)))

    def get_tree_marker_id(self) -> int:
        if self.tree is None:
            return 0
        return int(self.tree.get_status().get("tree_id", 0))

    def set_cam2_low_power(self, enabled: bool, hz: float = 1.0) -> None:
        if self.tree is not None and hasattr(self.tree, "set_low_power_mode"):
            self.tree.set_low_power_mode(enabled, hz=hz)

    def lock_cam1_still_1080(self) -> bool:
        return bool(self.cam1.lock_still_1080()) if self.cam1 is not None else False

    def unlock_cam1_preview_640(self) -> None:
        if self.cam1 is not None:
            self.cam1.unlock_preview_640()

    def capture_cam1_burst(self, n_frames: int, interval_s: float) -> list[np.ndarray]:
        if self.cam1 is None:
            return []
        return list(self.cam1.capture_burst_frames(n_frames, interval_s))

    def drive_cruise(self, speed_mm_s: int = 250) -> bool:
        if self.uart is None:
            return False
        from uart_health import pack_cmd_drive

        payload = pack_cmd_drive(
            int(speed_mm_s),
            max_dist_mm=0,
            mode=int(DriveMode.CRUISE_PID),
            flags=int(DriveFlags.USE_IMU_CURVE_DIFF),
        )
        res = self.uart.send_command(0x30, payload, wait_ack=True, timeout_s=0.15, retries=3)
        return bool(res.get("ok"))

    def drive_stop(self) -> bool:
        if self.uart is None:
            return False
        from uart_health import pack_cmd_stop

        payload = pack_cmd_stop(reason=int(StopReason.NORMAL))
        res = self.uart.send_command(0x31, payload, wait_ack=True, timeout_s=0.15, retries=3)
        return bool(res.get("ok"))

    def drive_step_forward(self, dist_mm: int, speed_mm_s: int = 100) -> Optional[StepDonePayload]:
        if self.uart is None:
            return None
        res = self.uart.execute_motion_stereo_step(dist_mm=dist_mm, speed_mm_s=speed_mm_s, timeout_s=5.0)
        return res.get("step_done") if res.get("ok") else None

    def stop_arm_only(self) -> bool:
        if self.uart is None:
            return False
        return bool(self.uart.send_stop_arm_only().get("ok"))

    def arm_home(self, action: int) -> bool:
        if self.uart is None:
            return False
        return bool(self.uart.send_cmd_arm_home(action).get("ok"))

    def arm_move(self, base_deg: float, sh_deg: float, el_deg: float, speed_pct: int = 60) -> bool:
        if self.uart is None:
            return False
        return bool(self.uart.send_cmd_arm_move(base_deg, sh_deg, el_deg, speed_pct=speed_pct).get("ok"))

    def arm_linear(self, delta_r_mm: float, delta_z_mm: float, speed_mm_s: int = 80, step_mm: int = 4) -> bool:
        if self.uart is None:
            return False
        return bool(self.uart.send_cmd_arm_linear(delta_r_mm, delta_z_mm, speed_mm_s=speed_mm_s, step_mm=step_mm).get("ok"))

    def gripper(self, action: int, angle_deg: int = 0) -> bool:
        if self.uart is None:
            return False
        return bool(self.uart.send_cmd_gripper(action, angle_deg).get("ok"))
