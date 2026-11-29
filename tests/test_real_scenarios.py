from b601.real_scenarios import (
    run_t1_vision_sorting,
    run_t2_precision_stacking,
    run_t3_heavy_payload,
    run_t4_peg_in_hole,
    run_t5_surface_wiping,
    run_t6_obstacle_avoidance,
    run_t7_hil_fault_drill,
)


def test_t1_vision_sorting_hac_de():
    res = run_t1_vision_sorting("hac_de", seed=601)
    assert res["success"] is True, res
    assert res["slew_violations"] == 0
    assert res["unexpected_contacts"] == []


def test_t2_precision_stacking_hac_de():
    res = run_t2_precision_stacking("hac_de", seed=602)
    assert res["success"] is True, res
    assert res["tower_standing"] is True


def test_t3_heavy_payload_0_5kg_and_8N_slip_control():
    ok_res = run_t3_heavy_payload("hac_de", mass_kg=0.5, gripper_force_limit=60.0)
    assert ok_res["success"] is True, ok_res
    assert 0.15 < ok_res["observer_carry_peak_kg"] < 1.1

    slip_res = run_t3_heavy_payload("hac_de", mass_kg=1.5, gripper_force_limit=8.0)
    assert slip_res["slipped_or_dropped"] is True


def test_t4_peg_in_hole_with_contact_freeze():
    res = run_t4_peg_in_hole("hac_de", clearance_mm=3.0)
    assert res["success"] is True, res
    assert res["observer_drift_during_contact_kg"] < 0.05


def test_t5_surface_wiping_with_contact_freeze():
    res = run_t5_surface_wiping("hac_de")
    assert res["success"] is True, res
    assert res["contact_coverage_fraction"] >= 0.85
    assert res["observer_drift_during_wiping_kg"] < 0.05


def test_t6_obstacle_avoidance_zero_wall_collisions():
    res = run_t6_obstacle_avoidance("hac_de", wall_height_m=0.18)
    assert res["success"] is True, res
    assert res["wall_collisions"] == 0


def test_t7_hil_fault_drill_all_checks():
    res = run_t7_hil_fault_drill("hac_de")
    assert res["success"] is True, res
    assert res["T7a_pass"] and res["T7b_pass"]
    assert res["T7c_disturbance_damped_settle_pass"]
    assert res["T7d_lifecycle_enable_run_stop_pass"]
