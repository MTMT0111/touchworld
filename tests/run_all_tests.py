from __future__ import annotations

import unittest
from tests.test_replay import ReplayTests  # Include CLI and negative cases in this suite.
from tests.test_touchworld_system import (
    test_2x3_equal_power_funneling_and_counterfactual_cpa_and_breadcrumbs,
    test_bidirectional_udp_virtual_glove_and_watchdog,
    test_binary_protocol_alignment_and_crc8,
    test_config_loader_and_voxel_gap_and_export,
    test_persistent_world_memory_retains_stairs_and_right_ramp_after_head_turn,
    test_record3d_quaternion_rotation,
    test_record_and_replay_roundtrip,
    test_semantic_assistant_and_calib_wizard,
    test_standalone_gateway_http_and_websocket,
    test_system1_p99_latency_within_budget,
    test_trust_guard_vetoes_false_clear_on_glass_and_stale_memory,
)


class TouchWorldSystemTestSuite(unittest.TestCase):
    def test_01_protocol(self):
        test_binary_protocol_alignment_and_crc8()

    def test_02_trust_guard_veto(self):
        test_trust_guard_vetoes_false_clear_on_glass_and_stale_memory()

    def test_03_persistent_voxel_memory(self):
        test_persistent_world_memory_retains_stairs_and_right_ramp_after_head_turn()

    def test_04_funneling_cpa_breadcrumbs(self):
        test_2x3_equal_power_funneling_and_counterfactual_cpa_and_breadcrumbs()

    def test_05_p99_latency_budget(self):
        test_system1_p99_latency_within_budget()

    def test_06_config_and_voxel_export(self):
        test_config_loader_and_voxel_gap_and_export()

    def test_07_record3d_pose_rotation(self):
        test_record3d_quaternion_rotation()

    def test_08_semantic_assistant_and_calib(self):
        test_semantic_assistant_and_calib_wizard()

    def test_09_udp_virtual_glove_and_watchdog(self):
        test_bidirectional_udp_virtual_glove_and_watchdog()

    def test_10_gateway_http_and_ws(self):
        test_standalone_gateway_http_and_websocket()

    def test_11_record_and_replay(self):
        test_record_and_replay_roundtrip()


if __name__ == "__main__":
    unittest.main(verbosity=2)
