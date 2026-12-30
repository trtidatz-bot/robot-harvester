"""Unit test cho giao thức `0x25/0x44`, bugfix `fruit_detector`, Smart Burst, `Camera1Session` & `fsm_harvest.py`."""

from __future__ import annotations

import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np

VISION_DIR = Path(__file__).resolve().parents[1]
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

from fruit_detector import (
    OnnxYoloFruitDetector,
    letterbox_square,
    track_fruits_opencv_roi,
)
from fruit_scan_pipeline import (
    FruitScanPipeline,
    ScannedFruit3D,
    quick_verify_fruit_present,
)
from fsm_harvest import (
    HarvestFsmConfig,
    HarvestFsmController,
    compute_pre_approach_robot_mm,
)
from uart_health import (
    ArmDoneFlags,
    ArmDonePayload,
    ArmHomeAction,
    FsmState,
    GripperAction,
    ImuOdomFlags,
    ImuOdomPayload,
    MsgType,
    StepDoneFlags,
    StepDonePayload,
    StopReason,
    UartHealthReporter,
    arm_done_to_dict,
    imu_odom_to_dict,
    pack_arm_done,
    pack_cmd_arm_linear,
    pack_cmd_gripper,
    pack_cmd_stop,
    pack_frame,
    pack_imu_odom,
    unpack_arm_done,
)
from vision_config import (
    FRUIT_SAMPLE_CLASSES,
    SAFE_FOLD_BASE_DEG,
    TREE_STOP_FINAL_OFFSET_MM,
    default_camera_pose_config,
)


class TestUartArmProtocolV2(unittest.TestCase):
    def test_pack_unpack_arm_done_and_linear(self) -> None:
        ev = ArmDonePayload(
            cmd_seq=42,
            cmd_type=int(MsgType.CMD_ARM_LINEAR),
            arm_base_deg_x10=-900,
            arm_sh_deg_x10=1000,
            arm_el_deg_x10=-400,
            duration_ms=1234,
            status_flags=int(ArmDoneFlags.OK | ArmDoneFlags.GRIP_RELAXED),
            grip_angle_deg=100,
        )
        raw = pack_arm_done(ev)
        self.assertEqual(len(raw), 12)
        unpacked = unpack_arm_done(raw)
        self.assertEqual(unpacked, ev)
        d = arm_done_to_dict(unpacked)
        assert d is not None
        self.assertAlmostEqual(d["arm_base_deg"], -90.0)
        self.assertTrue(d["ok"])
        self.assertTrue(d["grip_relaxed"])

        lin_raw = pack_cmd_arm_linear(-30.0, -55.5, speed_mm_s=100, step_mm=4, flags=0)
        self.assertEqual(len(lin_raw), 8)
        self.assertEqual(pack_cmd_stop(int(StopReason.STOP_ARM_ONLY)), bytes([3, 0]))
        self.assertEqual(pack_cmd_gripper(int(GripperAction.CLOSE_SOFT_RELAX), 105), bytes([3, 105]))

        odom_raw = pack_imu_odom(
            ImuOdomPayload(flags=int(ImuOdomFlags.ARM_BUSY | ImuOdomFlags.ARM_HOMED))
        )
        self.assertEqual(len(odom_raw), 34)
        odom_dict = imu_odom_to_dict(ImuOdomPayload(flags=int(ImuOdomFlags.ARM_BUSY | ImuOdomFlags.ARM_HOMED)))
        assert odom_dict is not None
        self.assertTrue(odom_dict["arm_busy"])
        self.assertTrue(odom_dict["arm_homed"])

    def test_execute_arm_command_and_wait_via_0x25(self) -> None:
        reporter = UartHealthReporter()
        fake_ser = MagicMock()

        def _fake_write(data: bytes) -> int:
            seq = data[2]
            msg_type = data[3]

            def _reply() -> None:
                time.sleep(0.02)
                ack = pack_frame(1, MsgType.MSG_ACK, bytes([seq, msg_type]))
                reporter.process_rx_bytes(ack)
                time.sleep(0.02)
                done = pack_frame(
                    2,
                    MsgType.MSG_ARM_DONE,
                    pack_arm_done(
                        ArmDonePayload(
                            cmd_seq=seq,
                            cmd_type=msg_type,
                            arm_base_deg_x10=-900,
                            status_flags=int(ArmDoneFlags.OK | ArmDoneFlags.HOMED),
                        )
                    ),
                )
                reporter.process_rx_bytes(done)

            threading.Thread(target=_reply, daemon=True).start()
            return len(data)

        fake_ser.write.side_effect = _fake_write
        reporter._ser = fake_ser
        res = reporter.send_cmd_arm_home(int(ArmHomeAction.HOME_ALL_AND_FOLD), timeout_s=1.0)
        self.assertTrue(res["ok"])
        self.assertFalse(res["via_fallback"])
        self.assertTrue(res["arm_done_dict"]["homed"])

    def test_execute_arm_command_and_wait_fallback_0x22(self) -> None:
        reporter = UartHealthReporter()
        fake_ser = MagicMock()

        def _fake_write(data: bytes) -> int:
            seq = data[2]
            msg_type = data[3]

            def _reply() -> None:
                time.sleep(0.02)
                reporter.process_rx_bytes(pack_frame(1, MsgType.MSG_ACK, bytes([seq, msg_type])))
                time.sleep(0.05)
                reporter.process_rx_bytes(
                    pack_frame(2, MsgType.MSG_IMU_ODOM, pack_imu_odom(ImuOdomPayload(flags=int(ImuOdomFlags.ARM_BUSY))))
                )
                time.sleep(0.28)
                reporter.process_rx_bytes(
                    pack_frame(3, MsgType.MSG_IMU_ODOM, pack_imu_odom(ImuOdomPayload(flags=0)))
                )

            threading.Thread(target=_reply, daemon=True).start()
            return len(data)

        fake_ser.write.side_effect = _fake_write
        reporter._ser = fake_ser
        res = reporter.send_cmd_arm_linear(40.0, 0.0, timeout_s=1.5)
        self.assertTrue(res["ok"])
        self.assertTrue(res["via_fallback"])


class TestDetectorBugfixesAndSmartBurst(unittest.TestCase):
    def test_letterbox_and_class_aware_diameter(self) -> None:
        img = np.zeros((1130, 1080, 3), dtype=np.uint8)
        padded, gain, pad_x, pad_y = letterbox_square(img, (640, 640))
        self.assertEqual(padded.shape, (640, 640, 3))
        self.assertAlmostEqual(gain, 640.0 / 1130.0, places=4)
        self.assertGreater(pad_x, 0.0)
        self.assertAlmostEqual(pad_y, 0.0, places=1)

        det = OnnxYoloFruitDetector()
        self.assertEqual(det.class_names, FRUIT_SAMPLE_CLASSES)
        # Quả nhỏ 32 px ở 930 mm với diameter 35 mm -> KHÔNG bị drop như hằng 80 mm cũ
        calib = det._geom_helper._get_calib_for_shape(1080, 1920)
        out = np.zeros((1, 5, 16), dtype=np.float32)
        out[0, :, 0] = [320.0, 320.0, 22.0, 18.0, 0.90]
        b, s, c = det._decode_preds_to_boxes(out, 1080, 1130, letterbox=(gain, pad_x, pad_y))
        dets = det._boxes_to_detections(b, s, c, calib)
        self.assertEqual(len(dets), 1)
        self.assertEqual(dets[0].fruit_color, "fruit")
        self.assertLess(dets[0].est_z_apparent_mm, 1500.0)

    def test_track_roi_and_quick_verify(self) -> None:
        frame = np.full((640, 480, 3), (30, 120, 30), dtype=np.uint8)  # nền xanh lá thông
        # Vẽ quả bí ngô màu cam BGR (20, 120, 240)
        import cv2

        cv2.circle(frame, (240, 300), 22, (20, 120, 240), -1)
        tracked = track_fruits_opencv_roi(frame, [("pumpkin", (218, 278, 44, 44), 0.9)])
        self.assertEqual(len(tracked), 1)
        self.assertAlmostEqual(tracked[0][1][0], 240.0, delta=6.0)
        self.assertAlmostEqual(tracked[0][1][1], 300.0, delta=6.0)

        present, ratio = quick_verify_fruit_present(frame, (218, 278, 44, 44), "pumpkin")
        self.assertTrue(present)
        self.assertGreater(ratio, 0.2)

        empty = np.full((640, 480, 3), (30, 120, 30), dtype=np.uint8)
        present_empty, _ = quick_verify_fruit_present(empty, (218, 278, 44, 44), "pumpkin")
        self.assertFalse(present_empty)


class _FakeHarvestIo:
    def __init__(self, *, arm_homed: bool = False, elapsed_s: float = 0.0) -> None:
        self.match_active = True
        self.elapsed_s = elapsed_s
        self.arm_homed = arm_homed
        self.arm_angles = (SAFE_FOLD_BASE_DEG, 100.0, -40.0)
        self.odom_mm = 0.0
        self.tree_id = 1
        self.calls: list[str] = []
        self.low_power_history: list[bool] = []
        self.cam1_locked = False
        self.frame_empty_on_verify = True
        self.verify_calls = 0

    def get_match_state(self) -> tuple[bool, float]:
        return self.match_active, self.elapsed_s

    def get_arm_flags(self) -> tuple[bool, bool, tuple[float, float, float]]:
        return False, self.arm_homed, self.arm_angles

    def get_odometry_mm(self) -> float:
        return self.odom_mm

    def get_tree_marker_id(self) -> int:
        return self.tree_id

    def set_cam2_low_power(self, enabled: bool, hz: float = 1.0) -> None:
        self.low_power_history.append(enabled)

    def lock_cam1_still_1080(self) -> bool:
        self.cam1_locked = True
        self.calls.append("lock_1080")
        return True

    def unlock_cam1_preview_640(self) -> None:
        self.cam1_locked = False
        self.calls.append("unlock_640")

    def capture_cam1_burst(self, n_frames: int, interval_s: float) -> list[np.ndarray]:
        self.verify_calls += 1
        if self.frame_empty_on_verify:
            return [np.full((1920, 1080, 3), (30, 120, 30), dtype=np.uint8)]
        img = np.full((1920, 1080, 3), (30, 120, 30), dtype=np.uint8)
        import cv2

        cv2.circle(img, (500, 700), 30, (20, 120, 240), -1)
        return [img]

    def drive_cruise(self, speed_mm_s: int = 250) -> bool:
        self.calls.append("drive_cruise")
        return True

    def drive_stop(self) -> bool:
        self.calls.append("drive_stop")
        return True

    def drive_step_forward(self, dist_mm: int, speed_mm_s: int = 100) -> StepDonePayload:
        self.calls.append(f"drive_step:{dist_mm}")
        self.odom_mm += float(dist_mm)
        return StepDonePayload(delta_y_mm_x10=dist_mm * 10, status_flags=int(StepDoneFlags.SETTLED | StepDoneFlags.GYRO_BIAS_OK))

    def stop_arm_only(self) -> bool:
        self.calls.append("stop_arm_only")
        return True

    def arm_home(self, action: int) -> bool:
        self.calls.append(f"arm_home:{action}")
        self.arm_homed = True
        return True

    def arm_move(self, base_deg: float, sh_deg: float, el_deg: float, speed_pct: int = 60) -> bool:
        self.calls.append(f"arm_move:{base_deg:.0f},{sh_deg:.0f},{el_deg:.0f}")
        self.arm_angles = (base_deg, sh_deg, el_deg)
        return True

    def arm_linear(self, delta_r_mm: float, delta_z_mm: float, speed_mm_s: int = 80, step_mm: int = 4) -> bool:
        self.calls.append(f"arm_linear:{delta_r_mm:.0f},{delta_z_mm:.0f}")
        return True

    def gripper(self, action: int, angle_deg: int = 0) -> bool:
        self.calls.append(f"grip:{action},{angle_deg}")
        return True


def _sample_target() -> ScannedFruit3D:
    return ScannedFruit3D(
        target_id="pumpkin_1",
        fruit_class="pumpkin",
        confidence=0.92,
        marker_id=12,
        depth_source="stereo_3v",
        views_used=3,
        reproj_error_px=0.8,
        aruco_verified=True,
        fruit_cam_mm=np.array([0.0, 0.0, 480.0]),
        fruit_robot_mm=np.array([450.0, 125.0, 680.0]),
        fruit_arm_mm=np.array([450.0, 0.0, 5.0]),
        aim_robot_mm=np.array([450.0, 125.0, 676.0]),
        aim_arm_mm=np.array([450.0, 0.0, 1.0]),
        distance_cam_mm=480.0,
        radial_arm_xy_mm=450.0,
        in_workspace=True,
        detach_reachable=True,
        detach_vector_rz_mm=(-30.0, -55.0),
        ik_angles_deg=(0.0, 50.0, -30.0),
        center_px_last_view=(500.0, 700.0),
        bbox_last_view=(470, 670, 60, 60),
        pick_order=1,
    )


class TestHarvestFsm(unittest.TestCase):
    def test_defaults_locked(self) -> None:
        from vision_config import ARM_ORIGIN_ROBOT_MM, ARM_THETA_BASE_LIM, HOME_BASE_DEG, solve_arm_ik_mk2

        pose = default_camera_pose_config()
        self.assertEqual(pose["portrait_rotation"], "90_cw")
        self.assertEqual(HOME_BASE_DEG, -90.0)
        self.assertEqual(SAFE_FOLD_BASE_DEG, -85.0)
        self.assertEqual(ARM_THETA_BASE_LIM, (-92.0, 200.0))
        self.assertEqual(TREE_STOP_FINAL_OFFSET_MM, -125.0)
        aim = (550.0, 125.0, 680.0)
        p_pre = compute_pre_approach_robot_mm(aim, ARM_ORIGIN_ROBOT_MM, 70.0)
        ik_aim = solve_arm_ik_mk2(aim, arm_origin_robot_mm=ARM_ORIGIN_ROBOT_MM)
        ik_pre = solve_arm_ik_mk2(p_pre, arm_origin_robot_mm=ARM_ORIGIN_ROBOT_MM)
        self.assertTrue(ik_aim.reachable and ik_pre.reachable)
        self.assertAlmostEqual(ik_aim.theta_base_deg, ik_pre.theta_base_deg, places=4)
        self.assertAlmostEqual(float(np.linalg.norm(np.asarray(aim) - p_pre)), 70.0, places=4)

    def test_pre_homed_skips_full_home_and_picks_fruit(self) -> None:
        io = _FakeHarvestIo(arm_homed=True)
        pipe = MagicMock(spec=FruitScanPipeline)
        pipe.get_camera_pose.return_value = {"portrait_rotation": "none"}
        pipe.scan_three_point_stereo.return_value = {
            "ok": True,
            "targets": [_sample_target()],
        }
        fsm = HarvestFsmController(io, pipe, HarvestFsmConfig(num_trees=1), sleep_fn=lambda _s: None)
        final_state = fsm.run_match_once()
        self.assertEqual(final_state, FsmState.DONE)
        # Pha INIT_POSE đầu trận bỏ qua full home và chỉ về FOLD_ONLY (tiết kiệm ~8s)
        self.assertEqual(io.calls[0], f"arm_home:{int(ArmHomeAction.FOLD_ONLY)}")
        # Pha PRE_DELIVERY_REHOME cuối trận chạy lại HOME_ALL_AND_FOLD an toàn trước khi giao trái
        self.assertIn(f"arm_home:{int(ArmHomeAction.HOME_ALL_AND_FOLD)}", io.calls)
        self.assertIn("lock_1080", io.calls)
        self.assertIn("unlock_640", io.calls)
        self.assertEqual(io.low_power_history, [True, False])
        self.assertTrue(any(c.startswith("grip:3,") for c in io.calls))
        self.assertIn("arm_linear:-30,-55", io.calls)
        self.assertEqual(fsm.get_status()["picked_count"], 1)
        self.assertEqual(fsm.get_status()["delivered_count"], 1)

    def test_soft_cutoff_skips_new_tree_and_rehomes(self) -> None:
        io = _FakeHarvestIo(arm_homed=False, elapsed_s=225.0)
        pipe = MagicMock(spec=FruitScanPipeline)
        fsm = HarvestFsmController(io, pipe, HarvestFsmConfig(num_trees=3), sleep_fn=lambda _s: None)
        final_state = fsm.run_match_once()
        self.assertEqual(final_state, FsmState.DONE)
        pipe.scan_three_point_stereo.assert_not_called()
        self.assertEqual(fsm.get_status()["picked_count"], 0)
        # Vẫn đủ >25s trước mốc 300s -> pre-delivery re-home ALL
        self.assertGreaterEqual(io.calls.count(f"arm_home:{int(ArmHomeAction.HOME_ALL_AND_FOLD)}"), 2)

    def test_hard_cutoff_abort_retract_when_not_grasped(self) -> None:
        io = _FakeHarvestIo(arm_homed=True, elapsed_s=235.0)
        pipe = MagicMock(spec=FruitScanPipeline)
        fsm = HarvestFsmController(io, pipe, sleep_fn=lambda _s: None)
        fsm._safe_abort_retract("test_abort")
        self.assertEqual(io.calls[0], "stop_arm_only")
        self.assertEqual(io.calls[1], "grip:0,25")
        self.assertEqual(io.calls[2], "arm_linear:-80,0")
        self.assertEqual(fsm.get_status()["last_abort_reason"], "test_abort")

    def test_grace_window_finishes_grasped_fruit(self) -> None:
        now = [100.0]

        def _clock() -> float:
            return now[0]

        io = _FakeHarvestIo(arm_homed=True, elapsed_s=229.0)
        # Chuyển elapsed sang >= 230 ngay sau khi đóng kẹp
        orig_grip = io.gripper

        def _grip(action: int, angle_deg: int = 0) -> bool:
            ok = orig_grip(action, angle_deg)
            if action == int(GripperAction.CLOSE_SOFT_RELAX):
                io.elapsed_s = 231.0
            return ok

        io.gripper = _grip  # type: ignore[method-assign]
        pipe = MagicMock(spec=FruitScanPipeline)
        cfg = HarvestFsmConfig(soft_cutoff_s=250.0, hard_cutoff_s=230.0, grace_finish_pick_s=6.0)
        fsm = HarvestFsmController(io, pipe, cfg, clock_fn=_clock, sleep_fn=lambda _s: None)
        ok = fsm._pick_single_fruit(_sample_target(), tree_deadline_mono=999.0)
        self.assertTrue(ok)
        self.assertIn("arm_linear:-30,-55", io.calls)
        self.assertEqual(fsm.get_status()["picked_count"], 1)

    def test_dynamic_tree_config_update_and_validation(self) -> None:
        from vision_config import parse_tree_marker_to_index, validate_camera_pose_config

        cfg_str = validate_camera_pose_config(
            {
                "tree_tag_to_stop1_mm": 85.0,
                "tree_stop_final_offset_mm": -140.0,
                "tree_marker_to_index": "1:1,2:2,3:3,4:1,5:2,6:3",
            }
        )
        self.assertEqual(cfg_str["tree_tag_to_stop1_mm"], 85.0)
        self.assertEqual(cfg_str["tree_stop_final_offset_mm"], -140.0)
        self.assertEqual(cfg_str["tree_marker_to_index"]["6"], 3)

        cfg_dict = validate_camera_pose_config({"tree_marker_to_index": {"1": 1, "4": 2, "5": 3}})
        self.assertEqual(cfg_dict["tree_marker_to_index"], {"1": 1, "4": 2, "5": 3})

        with self.assertRaises(ValueError):
            parse_tree_marker_to_index("bad_token")
        with self.assertRaises(ValueError):
            parse_tree_marker_to_index("1:99")

        io = _FakeHarvestIo(arm_homed=True)
        pipe = MagicMock(spec=FruitScanPipeline)
        pipe.get_camera_pose.return_value = cfg_str
        fsm = HarvestFsmController(io, pipe, sleep_fn=lambda _s: None)
        self.assertEqual(fsm.cfg.tree_tag_to_stop1_mm, 85.0)
        self.assertEqual(fsm.cfg.tree_marker_to_index[6], 3)
        self.assertEqual(fsm._should_stop_for_tree(6), 3)

        fsm.update_tree_config(
            {
                "tree_tag_to_stop1_mm": 120.0,
                "tree_stop_final_offset_mm": -100.0,
                "tree_marker_to_index": {"4": 1, "5": 2},
            }
        )
        st = fsm.get_status()
        self.assertEqual(st["tree_tag_to_stop1_mm"], 120.0)
        self.assertEqual(st["tree_stop_final_offset_mm"], -100.0)
        self.assertEqual(st["tree_marker_to_index"], {"4": 1, "5": 2})
        self.assertEqual(fsm._should_stop_for_tree(4), 1)
        self.assertIsNone(fsm._should_stop_for_tree(1))


if __name__ == "__main__":
    unittest.main()
