# Phase 2, agent D: test results of `greenhouse_base_executive` (GENERATED, do not edit)

Source: `pytest.xml` (pytest junit XML of the run) and `ros2_ws/sim_results/a5/phase2_d/results.json`; private DDS domain 75. Script: `ros2_ws/src/greenhouse_base_executive/scripts/gen_results_md.py`. Rules: `PHASE2_TESTS_D.md`. Level L0-L2: no simulation, no robot.

**Totals: 51 tests, 0 failures, 0 errors, 0 skipped.**

| file | test | result | s |
|---|---|---|---|
| test_drive_logic | test_R3_ideal_plant_stop_accuracy_9_cases | PASS | 0.01 |
| test_drive_logic | test_R3_positive_control_impossible_tolerance_fails | PASS | 0.00 |
| test_drive_logic | test_R3_lag_plant_reported_not_gated | PASS | 0.00 |
| test_drive_logic | test_R4_speed_and_accel_limits[1.0-0.2] | PASS | 0.00 |
| test_drive_logic | test_R4_speed_and_accel_limits[2.5-1.0] | PASS | 0.00 |
| test_drive_logic | test_R4_speed_and_accel_limits[0.3-0.3] | PASS | 0.00 |
| test_drive_logic | test_R4_goal_speed_zero_uses_default_and_clamp_1mps_to_limit | PASS | 0.00 |
| test_drive_logic | test_R7_reverse_negative_commands_and_accuracy | PASS | 0.00 |
| test_drive_logic | test_zero_distance_succeeds_immediately | PASS | 0.00 |
| test_drive_logic | test_R2_logic_odom_lost_never_and_stale | PASS | 0.00 |
| test_drive_logic | test_R9_logic_timeout_and_default_timeout | PASS | 0.00 |
| test_drive_logic | test_R8_logic_blocked | PASS | 0.00 |
| test_drive_logic | test_nonfinite_goals_invalid | PASS | 0.00 |
| test_row_drive_node | test_R1_R5_success_zero_feedback_and_node_stop_accuracy | PASS | 4.12 |
| test_row_drive_node | test_R3_node_second_case_and_R7_reverse | PASS | 3.28 |
| test_row_drive_node | test_R1_cancel_zero | PASS | 1.04 |
| test_row_drive_node | test_R1_R9_timeout_zero | PASS | 2.16 |
| test_row_drive_node | test_R2b_R1_odom_lost_mid_drive | PASS | 2.05 |
| test_row_drive_node | test_R2a_R1_odom_never | PASS | 0.64 |
| test_row_drive_node | test_R1_R8_blocked_zero | PASS | 1.45 |
| test_row_drive_node | test_R1_node_destroy_during_drive_publishes_zero | PASS | 1.46 |
| test_row_drive_node | test_R6_single_goal_invalid_and_zero_distance | PASS | 3.18 |
| test_row_drive_node | test_R4_node_goal_asks_1mps_is_clamped | PASS | 3.39 |
| test_safety_logic | test_S2_healthy_is_AND_exhaustive_1024 | PASS | 0.01 |
| test_safety_logic | test_S2_single_failures_and_all_45_pairs_name_the_earlier_condition | PASS | 0.00 |
| test_safety_logic | test_S1_flag_mapping_one_flag_at_a_time | PASS | 0.00 |
| test_safety_logic | test_S3_stale_and_never_fail_closed_logic | PASS | 0.00 |
| test_safety_logic | test_S5_missing_flag_or_gpio_fails_closed | PASS | 0.00 |
| test_safety_logic | test_S6_clock_ok_rule | PASS | 0.00 |
| test_safety_logic | test_parse_dynamic_joint_state_picks_the_esp32_joint | PASS | 0.00 |
| test_safety_node | test_S3a_no_input_ever_first_message_unhealthy | PASS | 0.43 |
| test_safety_node | test_S3b_S3c_input_stops_then_resumes | PASS | 0.98 |
| test_safety_node | test_S4_rate_and_header | PASS | 3.44 |
| test_safety_node | test_S1_mapping_through_the_node[estop-1.0-estop-True] | PASS | 0.46 |
| test_safety_node | test_S1_mapping_through_the_node[watchdog-1.0-watchdog-True] | PASS | 0.46 |
| test_safety_node | test_S1_mapping_through_the_node[fault-1.0-fault-True] | PASS | 0.45 |
| test_safety_node | test_S1_mapping_through_the_node[homing-1.0-homing-True] | PASS | 0.45 |
| test_safety_node | test_S1_mapping_through_the_node[link_ok-0.0-link_ok-False] | PASS | 0.45 |
| test_safety_node | test_S1_mapping_through_the_node[enabled-0.0-enabled-False] | PASS | 0.46 |
| test_safety_node | test_S1_mapping_through_the_node[position_valid_arm-0.0-position_valid_arm-False] | PASS | 0.46 |
| test_safety_node | test_S1_mapping_through_the_node[position_valid_steer-0.0-position_valid_steer-False] | PASS | 0.46 |
| test_safety_node | test_S1_mapping_through_the_node[fault_code-77.0-fault_code-77] | PASS | 0.46 |
| test_safety_node | test_S1_mapping_through_the_node[battery_v-11.5-battery_v-11.5] | PASS | 0.46 |
| test_safety_node | test_S5_missing_esp32_joint_or_flag_fails_closed | PASS | 0.52 |
| test_safety_node | test_S6_controllers_ok_active_inactive_and_service_absent | PASS | 1.64 |
| test_safety_node | test_S6_no_controller_manager_ever_is_unhealthy_and_bench_option | PASS | 1.43 |
| test_safety_node | test_S6_clock_ok_through_the_node | PASS | 0.61 |
| test_twist_mux_process | test_M3_sequence | PASS | 13.48 |
| test_twist_mux_yaml | test_M1_topics_locks_priorities_timeouts | PASS | 0.00 |
| test_twist_mux_yaml | test_M2_launch_file_remap_bench_override_and_not_wired | PASS | 0.05 |
| test_twist_mux_yaml | test_M2_row_drive_and_safety_yaml_keys_are_declared_parameters | PASS | 0.00 |

## Measured values (written by the tests)

| key | value |
|---|---|
| M3_a_msgs_without_lock_publisher | 0 |
| M3_b_msgs_with_lock_false_1.5s | 28 |
| M3_c_msgs_while_locked_1.5s | 0 |
| M3_c_zero_twist_published_on_lock | False |
| M3_e_output_stops_after_lock_publisher_dies_s | 0.503879 |
| R2a_odom_never_result_after_s | 0.0207259 |
| R2b_odom_lost_detect_s | 0.511239 |
| R2b_travelled_vs_freeze_m | -5.96046e-10 |
| R3_PC_worst_error_m | 0.00146446 |
| R3_ideal_case_count | 9 |
| R3_ideal_errors_m | 0.3m_0.1mps=-0.00118797; 0.3m_0.2mps=-0.00146446; 0.3m_0.3mps=-0.00116751; 1.0m_0.1mps=-0.00118797; 1.0m_0.2mps=-0.00146446; 1.0m_0.3mps=-0.00141055; 2.5m_0.1mps=-0.00118797; 2.5m_0.2mps=-0.00146446; 2.5m_0.3mps=-0.00141055 |
| R3_ideal_max_abs_error_m | 0.00146446 |
| R3_lag_tau0.15_errors_m | 0.3m_0.1mps=0.00476288; 0.3m_0.3mps=0.00519498; 1.0m_0.2mps=0.00603333; 2.5m_0.1mps=0.00476288; 2.5m_0.3mps=0.0061679 |
| R3_node_0.5m_0.3mps | feedback_count=68; max_cmd=0.283083; plant_error_m=-0.00129682; reported_error_m=-0.00129682; zero_messages_at_end=3 |
| R4_0.3m_0.3mps | cap=0.3; max_cmd=0.22; worst_accel=0.2; worst_decel=0.15 |
| R4_1.0m_0.2mps | cap=0.2; max_cmd=0.2; worst_accel=0.2; worst_decel=0.15 |
| R4_2.5m_1.0mps | cap=0.3; max_cmd=0.3; worst_accel=0.2; worst_decel=0.15 |
| R7_node_reverse_-0.3m | plant_error_m=0.000977748 |
| R8_logic_blocked_after_s | 3.1 |
| R8_node_blocked_after_s | 0.825329 |
| R9_timeout_result_after_s | 1.53989 |
| S2_combinations_checked | 1024 |
| S2_healthy_combinations | 1 |
| S2_pairs_checked | 45 |
| S3a_messages_checked | 20 |
| S3b_detect_stale_s | 0.519227 |
| S3c_recover_s | 0.0415148 |
| S4_message_count | 151 |
| S4_rate_hz_measured | 50.0041 |
| S6_service_absent_detect_s | 1.00358 |
