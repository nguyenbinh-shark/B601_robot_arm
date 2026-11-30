# Graph Report - B601_robot_arm  (2026-11-29)

## Phạm vi và chất lượng dữ liệu

- Graphify quét 168 tệp thuộc nhóm mã. Có 100 tệp sinh nút AST. 68 tệp JSON dữ liệu không sinh nút. Ngoài ra, 29 tệp tài liệu được kiểm tra, gồm DOCX đọc qua XML. Trong đó có 28 tệp có nội dung và một tệp văn bản rỗng.
- 64 PDF được quét lớp văn bản trên 2.960 trang. 47 trang không có chữ trích xuất được. Nút ngữ nghĩa của bài báo dựa vào các đoạn và trang có bằng chứng.
- 38 ảnh được xem. 12 video không có âm thanh, mỗi video được lập chỉ mục từ ba khung đại diện.
- Token ngữ nghĩa của Codex không được trả về theo từng tác vụ. Số 0 trong mục token là giá trị ghi nhận cho phân tích cục bộ, chưa tính lượt đọc ngữ nghĩa.
- Thống kê nguồn và chẩn đoán đồ thị nằm trong phần kiểm tra phía dưới.

## Corpus Check
- Kiểm kê ban đầu 310 tệp. Tổng 311 tệp sau khi đọc thêm DOCX bằng XML.

## Summary
- 2217 nodes · 5873 edges · 147 communities (132 shown, 15 thin omitted)
- Extraction: 92% EXTRACTED · 8% INFERRED · 0% AMBIGUOUS · INFERRED: 453 edges (avg confidence: 0.9)
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- Kịch bản kiểm thử MuJoCo
- Dựng video và quỹ đạo
- Đối chiếu bộ điều khiển
- Đồ thị luật HAC
- Cấu hình và CAN ảo
- Trạng thái và an toàn
- Luật HAC thích nghi
- Giao tiếp CAN và kiểm toán
- Tác vụ thao tác T1–T7
- Tuning HAC và mô hình
- Nội suy HAC theo tải
- Nhận thức RGB-D
- Sai số bám và lực kẹp
- Cảnh MuJoCo và nhiễu
- Benchmark HAC ngoại tuyến
- Giao thức RobStride
- Tác vụ gắp và lau
- Chế độ Control Studio
- Camera RealSense thật
- Hiệu chuẩn tay–mắt
- Các mốc thực nghiệm
- Thị giác máy tính
- Pilot tuning HAC
- Kiểm tra thiết bị RGB-D
- Kiểm soát lệnh động cơ
- HAL và chuẩn bị phần cứng
- Vòng điều khiển C++
- Phiên MuJoCo và telemetry
- Độ sâu và point cloud
- ROS và camera mô phỏng
- Control Studio và bảng điều khiển
- Báo cáo thực nghiệm HAC
- Nhật ký kiểm thử B601
- Ước lượng cấu trúc 3D
- SimulationNode
- realsense bridge.cpp
- hac report video manifest.json
- NativePayloadObserver
- ArmSession
- native rt.py
- B601ObserverState
- 04. Bản Thiết kế Chi
- test hac optimize.py
- 3. Bảng So sánh Các
- Phân tích HAC Differential Evolution
- Kết quả thí nghiệm
- camera config.py
- test feedback compare.py
- hac rt.cpp
- Mốc 16 · Control Studio,
- Lecture 14: Applications of 3D
- Lecture 8: Structure from Motion
- pick place plan.py
- Workflow phát triển B601-RS
- grasp sim.py
- SimLink
- Tài liệu kỹ thuật
- Tuning lại sáu mặt luật
- Kết quả chính
- Chuẩn bị Giai đoạn A
- GraspSimulation
- can audit.py
- .update
- Nguồn và mô hình B601-RS
- 1. Năm Khoảng trống Nghiên
- . init
- 2.1. Ba bài báo khoa
- VLA video reference list
- . init
- M04 · Benchmark độc lập
- hac extended video manifest.json
- Tối ưu bằng tìm kiếm
- Tuning lại mặt luật HAC
- Planner
- SceneCameras
- Bản đồ tải–tầm với và
- Gắp–đặt MoveIt MuJoCo với servo
- B601RsIntrinsics
- Cấu trúc repo
- 03. Ba Đề xuất Bài
- CsvRecording
- SpatialEight
- Bảng điều khiển desktop và
- HAC DE trên ba quỹ
- So sánh phản hồi HAC,
- reBot Arm B601-RS · Điều
- RsHandle
- 3D Gaussian Splatting, 3DV Tutorial
- Computer Vision Lecture 1 –
- Generative Adversarial Networks and Probabilistic
- Epipolar Geometry, Photogrammetry and 3D
- 1.2. Đặc tả Từng Module,
- Lecture 15: Deep Generative Models
- Lecture 18: Reinforcement Learning
- .run diagnostic action
- MultiCameraView
- mj camera optical matrix
- M09 · Benchmark tải độc
- Bản đồ tải–tầm với và
- Gắp–đặt MoveIt MuJoCo với servo
- So sánh HAC, PID và
- Python simulation dependencies
- 01. Tổng hợp Tài liệu
- Lưu trữ thí nghiệm B601-RS
- ros scene.py
- Quỹ đạo dài ở tầm
- B601RsDeviceInfo
- Baseline HAC demonstration playlist
- Kiểm tra co giãn GUI,
- Đồng bộ app, RViz và
- desktop rviz.py
- VLA lecture resource links
- Extended HAC demonstration playlist
- make segments
- M02a · Pilot cấu trúc
- Mốc 12 · Bộ quan
- Hedge-Algebra-Based Joint Control of a
- Real-time constraint-based planning and control
- NVP-HRI: Zero shot natural voice
- Effects of Human-Like Characteristics in
- Open X-Embodiment: Robotic Learning Datasets
- Camera Calibration, Vision Algorithms for
- Point Feature Detection and Matching,
- Computer Graphics 10 – Kinematics
- Triangulation, Carnegie Mellon 16-385
- Computer Graphics 9 – Orientation
- Reinforcement Learning, Stanford CS231n Lecture
- Computer Vision Lecture 2 –
- RANSAC, CS4501 Introduction to Computer
- Multi-View Stereo, Lecture 20
- Generative Models Part 1, Stanford
- 3D Vision, Stanford CS231n Lecture
- Robot Learning, Stanford CS231n Lecture
- Phần Phản biện Đóng vai
- Seeed reBot Arm B601-DM industrial
- Neural Networks, Introduction to Computer
- 3D Representations, Introduction to Computer
- Lecture 17: Robot Kinematics
- Thay thế mô hình IntelRealsense
- M07 · Kiểm tra scene
- M08 · Tuning trực tiếp
- M13 · Khép vòng RGB-D
- M15 · Ma trận Sim-to-Real
- Đồng bộ app, RViz và
- DummyDynamics
- fetch.sh
- start sim.sh

## God Nodes (most connected - your core abstractions)
1. `HardwareSession` - 63 edges
2. `Desktop` - 56 edges
3. `read()` - 55 edges
4. `digest()` - 54 edges
5. `Nhật ký thí nghiệm` - 52 edges
6. `GraspSimulation` - 50 edges
7. `Trạng thái dự án B601-RS` - 49 edges
8. `Reference` - 46 edges
9. `BringupProfile` - 44 edges
10. `make_model()` - 44 edges

## Surprising Connections (you probably didn't know these)
- `run_observer_contact_benchmark()` --conceptually_related_to--> `Payload observer under contact and jitter`  [INFERRED]
  b601/plant_perturbations.py → artifacts/real_tasks/contact_observer.png
- `Phân tích HAC Differential Evolution ứng viên 61 và đối chiếu HAC_RX150` --references--> `b601_hac_de_infer()`  [EXTRACTED]
  artifacts/hac_analysis/HAC_DE_phan_tich_va_doi_chieu_RX150.pdf → native/hac_rt.cpp
- `test_desktop_studio_gui_mode_switch_and_views()` --uses--> `SessionMode`  [INFERRED]
  tests/test_control_studio.py → b601/app_session.py
- `test_mock_camera_clipping_pointcloud_and_sync()` --uses--> `CameraRole`  [INFERRED]
  tests/test_hw_cameras.py → b601/camera_config.py
- `test_overhead_and_wrist_rgbd_perception_accuracy()` --uses--> `CameraRole`  [INFERRED]
  tests/test_perception_hand_eye.py → b601/camera_config.py

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Các tầng trong kiến trúc đề xuất GeoComp-VLA** — vla_research_output_04_best_proposal_blueprint_vlm_semantic_backbone, vla_research_output_04_best_proposal_blueprint_dual_scale_3d_encoder, vla_research_output_04_best_proposal_blueprint_sensorless_wrench_observer, vla_research_output_04_best_proposal_blueprint_action_impedance_flow_matching_expert, vla_research_output_04_best_proposal_blueprint_mit_impedance_low_level_loop [EXTRACTED 1.00]

## Communities (147 total, 15 thin omitted)

### Community 0 - "Kịch bản kiểm thử MuJoCo"
Cohesion: 0.06
Nodes (27): Extended trajectory and torque boundaries, issues(), LoadCase, LoadTrial, ReadyLine, Trial, analyze(), boundary() (+19 more)

### Community 1 - "Dựng video và quỹ đạo"
Cohesion: 0.05
Nodes (60): B601 two-view simulation overview, Payload step render for HAC report, artifacts/hac_extended/latex/figures, Báo cáo HAC B601-RS, extended.tex, generated.tex, main.tex, Far figure-eight simulation frame (+52 more)

### Community 2 - "Đối chiếu bộ điều khiển"
Cohesion: 0.11
Nodes (55): HAC, PID and Mamdani feedback comparison, audit(), benchmark(), build(), checked_screen(), comparison(), digest(), family_search() (+47 more)

### Community 3 - "Đồ thị luật HAC"
Cohesion: 0.07
Nodes (34): Adaptive HAC payload transitions, Joint J1 adaptive HAC rule surface, Joint J2 adaptive HAC rule surface, Joint J3 adaptive HAC rule surface, Joint J4 adaptive HAC rule surface, Joint J5 adaptive HAC rule surface, Joint J6 adaptive HAC rule surface, load_data() (+26 more)

### Community 4 - "Cấu hình và CAN ảo"
Cohesion: 0.10
Nodes (27): classify_grasp_state(), GraspState, GripperHardwareConfig, motor_to_opening_m(), opening_to_motor_command(), default_b601_rs_config(), FaultPolicy, GripperBringupConfig (+19 more)

### Community 5 - "Trạng thái và an toàn"
Cohesion: 0.12
Nodes (20): HardwareSession, SessionMode, check_p0_1_can_watchdog_bypass(), check_p0_2_gripper_tx_missing(), check_p0_3_enable_stop_and_thread_guard(), check_p0_4_low_energy_damped_hold_drop(), check_p0_5_loopback_sign_zero_and_tx_bypass(), check_p1_1_gripper_stroke_and_friction() (+12 more)

### Community 6 - "Luật HAC thích nghi"
Cohesion: 0.04
Nodes (49): Bảng luật HAC thích nghi, J1 · 0 kg, J1 · 2.5 kg, J1 · 5 kg, J2 · 0 kg, J2 · 2.5 kg, J2 · 5 kg, J3 · 0 kg (+41 more)

### Community 7 - "Giao tiếp CAN và kiểm toán"
Cohesion: 0.09
Nodes (18): CanFrame, _extract_kernel_timestamp(), iter_capture_frames(), MockCanBus, SocketCanBus, write_capture_frame(), analyze_capture(), analyze_sign_check() (+10 more)

### Community 8 - "Tác vụ thao tác T1–T7"
Cohesion: 0.09
Nodes (28): Sim-to-real randomization sweep heatmap, sample_random_profile(), _attach_recording(), run_t1_vision_sorting(), run_t2_precision_stacking(), run_t4_peg_in_hole(), run_t6_obstacle_avoidance(), _summarize_log() (+20 more)

### Community 9 - "Tuning HAC và mô hình"
Cohesion: 0.11
Nodes (20): HAC tuning convergence and held-out comparison, Coordinate search and DE HAC optimization, Per-joint HAC rule refinement, HAC report tuning and holdout graphic, HAC rule surfaces and linguistic matrix, motion(), audit(), main() (+12 more)

### Community 10 - "Nội suy HAC theo tải"
Cohesion: 0.09
Nodes (23): JointHac, labels(), surfaces(), RuleBank, change(), current(), initial(), lift() (+15 more)

### Community 11 - "Nhận thức RGB-D"
Cohesion: 0.10
Nodes (24): heavy_waypoints(), make_xml(), ColorObjectSpec, detect_objects_rgbd(), DetectedObject, _dominant_cluster(), estimate_table_height(), _match_color_mask() (+16 more)

### Community 12 - "Sai số bám và lực kẹp"
Cohesion: 0.12
Nodes (18): realistic_default_profile(), _ffmpeg_exe(), main(), run(), trials(), combine_videos(), main(), _render() (+10 more)

### Community 13 - "Cảnh MuJoCo và nhiễu"
Cohesion: 0.15
Nodes (16): Realistic manipulation scenarios montage, apply_perturbations_to_model(), PerturbationProfile, _base_scene_root(), build_heavy_pick_model(), build_obstacle_model(), build_peg_in_hole_model(), build_sorting_model() (+8 more)

### Community 14 - "Benchmark HAC ngoại tuyến"
Cohesion: 0.14
Nodes (25): MuJoCo controller tracking benchmark, benchmark(), issues(), main(), plot(), summary(), prepare(), score() (+17 more)

### Community 15 - "Giao thức RobStride"
Cohesion: 0.18
Nodes (22): _encode_loopback_feedback(), JointHealth, CommType, decode_extended_id(), decode_faults(), decode_feedback(), encode_enable(), encode_extended_id() (+14 more)

### Community 16 - "Tác vụ gắp và lau"
Cohesion: 0.18
Nodes (18): Virtual CAN outage recovery trace, _execute_spline(), grasp_tcp_for_object(), _hold_pose(), _is_q_collision_free(), make_cartesian_spline(), make_joint_spline(), _move_to() (+10 more)

### Community 17 - "Chế độ Control Studio"
Cohesion: 0.14
Nodes (3): Desktop, _worker(), test_desktop_studio_gui_mode_switch_and_views()

### Community 18 - "Camera RealSense thật"
Cohesion: 0.09
Nodes (12): _B601RsDeviceInfo, _B601RsIntrinsics, infer_realsense_model(), NativeRealSense, discover_devices(), RealSenseCamera, RsDeviceInfo, Hiệu chuẩn tay–mắt D405 và D435i (+4 more)

### Community 19 - "Hiệu chuẩn tay–mắt"
Cohesion: 0.15
Nodes (14): MountType, calibrate_from_samples(), CalibrationResult, forward_kinematics_gripper(), _mean_se3(), _se3_from_vec6(), _skew(), _solve_axb_joint() (+6 more)

### Community 20 - "Các mốc thực nghiệm"
Cohesion: 0.07
Nodes (30): M06 · Khép kiểm chứng MuJoCo · 2026-11-27, simulation_tests.log, Co giãn GUI, ghi CSV và đồ thị · 2026-11-28, Cài Graphify cho Codex, Trạng thái dự án B601-RS, Hồ sơ báo cáo B601-RS · 2026-11-29, Hồ sơ trình chiếu HAC DE với quỹ đạo mở rộng · 2026-11-29, Mốc 15 · Ma trận Sim-to-Real Domain Randomization (T8) · 2026-11-29 (+22 more)

### Community 21 - "Thị giác máy tính"
Cohesion: 0.08
Nodes (28): Homogeneous coordinates, Image sensing and signal processing, Lecture 2: Image Formation, Orthographic and perspective projection, Difference-of-Gaussians detector, Lecture 3 supplement: SIFT Descriptor and Feature Matching, Nearest-neighbor distance ratio, Structure-from-motion feature matching (+20 more)

### Community 22 - "Pilot tuning HAC"
Cohesion: 0.13
Nodes (13): aggregate(), benchmark(), build_refined(), coordinates(), evaluate(), first_candidates(), freeze(), joint_knots() (+5 more)

### Community 23 - "Kiểm tra thiết bị RGB-D"
Cohesion: 0.18
Nodes (13): CameraRole, match_timestamp_stream(), check_pointcloud_npz(), main(), run_calibrate_cli(), save_rgbd_bundle(), summarize_rgbd_capture(), Lớp camera thật D405 + D435i và hiệu chuẩn tay–mắt · 2026-11-28 (+5 more)

### Community 24 - "Kiểm soát lệnh động cơ"
Cohesion: 0.13
Nodes (7): Backend, CommandGuard, DynamicsError, Feedback, NominalDynamics, StateSampleError, TorquePD

### Community 25 - "HAL và chuẩn bị phần cứng"
Cohesion: 0.09
Nodes (24): models/upstream, VLA, M16 · Control Studio, Video Đa Góc Nhìn & Kiểm Toán Cuối · 2026-11-29, real_tasks_showcase.mp4, video_verification.json, Cấu hình passive_only, Cập nhật kiểm toán an toàn HIL & Biên vận hành Sim-to-Real (M10–M16), Cổng chuyển sang Giai đoạn C (Bắt buộc trước khi cấp lực) (+16 more)

### Community 26 - "Vòng điều khiển C++"
Cohesion: 0.15
Nodes (14): Payload observer under contact and jitter, check_p1_2_observer_contact_and_friction(), run_rt_benchmark(), Reference, load_locked_hac_de(), run_observer_contact_benchmark(), _simulate(), ArmLoop (+6 more)

### Community 27 - "Phiên MuJoCo và telemetry"
Cohesion: 0.14
Nodes (4): MuJoCoSimSession, read_trace(), Sample, test_mujoco_session_rgb_depth_and_soft_stop()

### Community 28 - "Độ sâu và point cloud"
Cohesion: 0.15
Nodes (7): CameraExtrinsics, apply_depth_range(), depth_to_pointcloud(), MockRgbdCamera, RgbdFrame, frame_to_base_pointcloud(), test_mock_camera_clipping_pointcloud_and_sync()

### Community 29 - "ROS và camera mô phỏng"
Cohesion: 0.12
Nodes (3): Simulated overhead and wrist RGB-D views, main(), check()

### Community 30 - "Control Studio và bảng điều khiển"
Cohesion: 0.17
Nodes (9): Joint J1 telemetry trace, SessionTelemetry, main(), TopModeBar, ros_command(), Kiểm chứng ứng dụng B601-RS Control Studio · 2026-11-28, Đối chiếu hồ sơ báo cáo và kiểm thử checkout · 2026-11-29, ArmSession đa chế độ (+1 more)

### Community 31 - "Báo cáo thực nghiệm HAC"
Cohesion: 0.11
Nodes (20): Ba quỹ đạo dài và các biên trong MuJoCo, Mômen J4 khi tải tăng lên 5 kg, Số 8 ở tầm xa và quét sát hai cận J1, Kiểm thử độc lập 22 ca trên MuJoCo, Quỹ đạo dài ở tầm xa và gần biên, Điều khiển HAC thích nghi tải cho B601-RS — báo cáo mở rộng, Ước lượng tải trên cửa sổ xung lượng, Ba quỹ đạo dài và các biên trong MuJoCo (hình LaTeX) (+12 more)

### Community 32 - "Nhật ký kiểm thử B601"
Cohesion: 0.10
Nodes (20): Bám quỹ đạo và ảnh hưởng khối lượng trên cùng bài T3 · 2026-11-29, Nhật ký thí nghiệm, Hiệu chuẩn ESP32 và mã SPI AS5048A, Hành trình cò AS5048A được kiểm tra trong CAD, Kiểm tra cò trượt, bánh răng đo góc và AS5048A · 2026-11-29, Kiểm tra hình học tay thu dữ liệu có cò bóp · 2026-11-29, Kiểm tra lắp ghép M3/M2 và bộ STL in 3D cụm sau AS5048A · 2026-11-29, M02b · Kiểm thử giao diện và HAC tham chiếu · 2026-11-27 (+12 more)

### Community 33 - "Ước lượng cấu trúc 3D"
Cohesion: 0.10
Nodes (20): Automatic scale selection, Difference of Gaussians, Point Feature Detection and Matching, Part 2, Scale-invariant feature transform, Bundle adjustment, Computer Vision Lecture 3 – Structure-from-Motion, Parallel Tracking and Mapping, Scale-invariant feature transform (+12 more)

### Community 35 - "realsense bridge.cpp"
Cohesion: 0.13
Nodes (6): b601_rs_grab(), b601_rs_list_devices(), b601_rs_open(), copy_info(), monotonic_seconds(), write_error()

### Community 36 - "hac report video manifest.json"
Cohesion: 0.11
Nodes (17): benchmark_lock, clips, combined, combined_sha256, fps, height, playback, width (+9 more)

### Community 37 - "NativePayloadObserver"
Cohesion: 0.20
Nodes (6): PayloadObserver, B601ObserverState, NativePayloadObserver, test_linear_payload_model_and_unobservable_hold(), test_native_observer_matches_python_step_by_step(), test_native_observer_variable_dt_and_contact_freeze()

### Community 38 - "ArmSession"
Cohesion: 0.14
Nodes (3): ArmSession, render_depth_colormap(), test_depth_colormap_handles_nan_and_bounds()

### Community 39 - "native rt.py"
Cohesion: 0.13
Nodes (5): NativeRefinedHac, NativeRtCore, Giai đoạn A chuẩn bị nối robot thật (B601-RS + CANable) · 2026-11-28, rt_benchmark.json, test_native_clamp_torque_and_nonfinite_guard()

### Community 40 - "B601ObserverState"
Cohesion: 0.11
Nodes (18): B601ObserverState, applied, count, damping, has_applied, has_previous, head, history (+10 more)

### Community 41 - "04. Bản Thiết kế Chi"
Cohesion: 0.12
Nodes (18): 1. Bối cảnh & Ràng buộc Phần cứng Thực tế (Đã kiểm chứng từ Workspace), 3. Tóm tắt Bản thiết kế GeoComp-VLA (04_best_proposal_blueprint.md), 4. Ba Việc Cần Làm Ngay Trong Tuần Đầu Tiên, 5. Danh mục Toàn bộ Báo cáo đã Tạo, 00. Tóm tắt Điều hành (Executive Summary — Đọc trong 5 phút), robot_B601.pdf, 2.1. Ước lượng Ngoại lực Không cảm biến (Sensorless Wrench Estimation), 2.2. Hàm Mục tiêu Huấn luyện (Conditional Flow Matching + Auxiliary Force Loss) (+10 more)

### Community 42 - "test hac optimize.py"
Cohesion: 0.21
Nodes (10): central_tables(), coordinate_batch(), de_batch(), load_checkpoint(), rank_selection(), score(), SearchSpace, tune() (+2 more)

### Community 43 - "3. Bảng So sánh Các"
Cohesion: 0.12
Nodes (17): 3. Bảng So sánh Các Mô hình VLA SOTA (2024–2026) dưới Ràng buộc RTX 4080 (16 GB), arXiv:2403.03954, arXiv:2406.09246, arXiv:2410.24164, arXiv:2501.15830, arXiv:2503.07511, arXiv:2503.14734, 2505.22159 (+9 more)

### Community 44 - "Phân tích HAC Differential Evolution"
Cohesion: 0.12
Nodes (16): So sánh benchmark HAC DE, tìm kiếm tọa độ, HAC Refined và PID bù tải, TCP RMSE theo nhóm ca độc lập, Đánh đổi độ bám TCP và độ mượt mômen, Miền vật lý và độ dốc cục bộ HAC DE, Trọng số gia tử và miền vật lý cố định, Độ cứng và tắt dần quanh trung hòa, Nút SQM của sai số vận tốc, Nút SQM của sai số vị trí và đầu ra (+8 more)

### Community 45 - "Kết quả thí nghiệm"
Cohesion: 0.12
Nodes (16): artifacts/adaptive, artifacts/baseline_demo, artifacts/desktop, artifacts/feedback_compare, artifacts/hac_extended, artifacts/hac_refine, artifacts/hac_report, artifacts/real_tasks (+8 more)

### Community 46 - "camera config.py"
Cohesion: 0.29
Nodes (12): CameraIntrinsics, default_dual_realsense_config(), _default_intrinsics(), DualCameraConfig, load_camera_config(), save_camera_config(), _single_from_dict(), _single_to_dict() (+4 more)

### Community 47 - "test feedback compare.py"
Cohesion: 0.18
Nodes (6): centroid(), Mamdani, PID, ZeroCorrection, test_mamdani_min_max_centroid_matches_quadrature(), test_pid_integrates_and_blocks_further_windup_at_saturation()

### Community 48 - "hac rt.cpp"
Cohesion: 0.14
Nodes (12): M12 · Nâng cấp C++17 Observer (dt biến thiên + contact_freeze) & Nhiễu Sim-to-Real · 2026-11-29, contact_observer.png, observer_contact_jitter.json, b601_hac_de_infer(), b601_observer_record_applied(), b601_observer_reset(), b601_observer_update(), b601_observer_update_dt() (+4 more)

### Community 49 - "Mốc 16 · Control Studio,"
Cohesion: 0.12
Nodes (16): models/upstream, models/upstream/hardware/B601_Data_Gripper_AS5048A, Mốc 10 · Kiểm toán lỗ hổng gốc (Red-Team Baseline) · 2026-11-29, Mốc 16 · Control Studio, Video & Khép Hồ sơ · 2026-11-29, benchmark.json, comparison.png, locked.json, preflight.json (+8 more)

### Community 50 - "Lecture 14: Applications of 3D"
Cohesion: 0.12
Nodes (16): Adaptive density control, Explicit Gaussian primitives and rasterization, Lecture 13: 3D Gaussian Splatting, NeRF and 3DGS rendering comparison, 3D human pose estimation, Hybrid 3DGS and surface mesh, Lecture 14: Applications of 3D Computer Vision and Graphics, Reconstructed human and scene data for robot training (+8 more)

### Community 51 - "Lecture 8: Structure from Motion"
Cohesion: 0.12
Nodes (16): Lecture 8 supplement: Incremental Structure from Motion, Loop closure and visual SLAM, Next best view selection, Repetitive structures and reconstruction failure, Affine measurement-matrix factorization, Global and incremental SfM, Joint recovery of camera matrices and 3D points, Lecture 8: Structure from Motion (+8 more)

### Community 52 - "pick place plan.py"
Cohesion: 0.16
Nodes (4): collision(), check(), exchange(), spin_until()

### Community 53 - "Workflow phát triển B601-RS"
Cohesion: 0.14
Nodes (15): Bắt đầu và tiếp tục, VLA, Quy tắc làm việc: B601-RS, Kỹ thuật và an toàn, Lệnh và dữ liệu, Trạng thái và dừng, Dùng Goal và tiếp tục sau gián đoạn, tài liệu OpenAI về Goals (+7 more)

### Community 54 - "grasp sim.py"
Cohesion: 0.16
Nodes (3): make_pinocchio_pair(), PinocchioDynamics, test_pinocchio_matches_mujoco_0kg_and_1kg()

### Community 55 - "SimLink"
Cohesion: 0.25
Nodes (3): DesktopSession, SimLink, test_simulation_snapshot_and_command_round_trip()

### Community 56 - "Tài liệu kỹ thuật"
Cohesion: 0.14
Nodes (14): M03 · Tìm kiếm ngoại tuyến · 2026-11-27, tuning_run.log, tuning.json, VLA, Mốc 2 · Tầng trên và HAC tham chiếu, demo_hac.json, demo_position.json, Bộ điều khiển HAC B601-RS (+6 more)

### Community 57 - "Tuning lại sáu mặt luật"
Cohesion: 0.14
Nodes (14): balance.log, pilot_checkpoint.json, pilot_tuning.log, selection_initial.json, traces.npz, balance_checkpoint.json, benchmark.json, comparison.png (+6 more)

### Community 58 - "Kết quả chính"
Cohesion: 0.14
Nodes (14): Kết quả chính, HAC_B601_RS_extended_LaTeX.zip, HAC_B601_RS_extended.pdf, HAC_B601_RS_extended.mp4, comparison.png, locked.json, domain_randomization.png, real_tasks_showcase.mp4 (+6 more)

### Community 59 - "Chuẩn bị Giai đoạn A"
Cohesion: 0.19
Nodes (8): Chuẩn bị Giai đoạn A nối robot thật (B601-RS + CANable) · 2026-11-28, rt_benchmark.json, b601_rs_bringup.json, b601_hac_infer(), Coordinate, coordinate(), fraction, index

### Community 60 - "GraspSimulation"
Cohesion: 0.22
Nodes (4): _make_overview_camera(), GraspSimulation, test_grasp_sim_live_controller_switch_position_to_hac_de(), test_grasp_simulation_with_arm_loop_and_ddq()

### Community 61 - "can audit.py"
Cohesion: 0.24
Nodes (8): bus_budget(), can_audit(), main(), quantize(), M05 · Replay HAL và CAN ngoại tuyến · 2026-11-27, can_offline.json, test_can_transport_budget(), test_signal_quantization()

### Community 63 - "Nguồn và mô hình B601-RS"
Cohesion: 0.15
Nodes (13): M01 · Đối chiếu mô hình và bước tích phân · 2026-11-27, model_audit_initial_contact.json, model_audit.json, Mốc 1 · Nguồn và mô hình, model_audit_initial_contact.json, model_audit.json, Nguồn và mô hình B601-RS, Tài liệu RobStride (+5 more)

### Community 64 - "1. Năm Khoảng trống Nghiên"
Cohesion: 0.17
Nodes (13): 1. Năm Khoảng trống Nghiên cứu Lớn (Research Gaps) Hiện nay, 2. Ma trận Đối chiếu: Gap ↔ Vũ khí Phần cứng & Kiến thức của Bạn, 3. Các Hướng Nghiên cứu BẮT BUỘC LOẠI BỎ THẲNG, 02. Phân tích Khoảng trống Nghiên cứu (Research Gaps 2025–2026), Gap 1: Đứt gãy "Pre-Contact vs. Post-Contact" trong Thao tác Tiếp xúc Lực (Contact-Rich Manipulation), Gap 2: Thiếu Biểu diễn 3D Đa tỷ lệ (Global-to-Sub-mm Multi-Scale 3D) ở các Lightweight VLA, Gap 3: Phụ thuộc Cảm biến Lực F/T Đắt tiền & Backbone Khổng lồ (> 3B–7B), Gap 4: Phát hiện Lỗi, Tự phục hồi & Ràng buộc An toàn Dựa trên Vật lý (Physics-Grounded Recovery & Safety) (+5 more)

### Community 66 - "2.1. Ba bài báo khoa"
Cohesion: 0.17
Nodes (12): 2.1. Ba bài báo khoa học gốc trong Workspace, 2. Tóm tắt Hệ thống Tài liệu Cục bộ, DOI: 10.1016/j.eswa.2024.126360, DOI: 10.1016/j.rcim.2023.102711, DOI: 10.1145/3714475, github.com/laiyuzhi/NVP-HRI, Paper 1: Real-time constraint-based planning and control of robotic manipulators for safe human–robot collaboration, Paper 2: NVP-HRI: Zero shot natural voice and posture-based human–robot interaction via large language model (+4 more)

### Community 67 - "VLA video reference list"
Cohesion: 0.17
Nodes (12): VLA video reference list, github.com, github.com, github.com, huggingface.co, huggingface.co, research.nvidia.com, www.physicalintelligence.comp... (+4 more)

### Community 69 - "M04 · Benchmark độc lập"
Cohesion: 0.18
Nodes (11): M04 · Benchmark độc lập · 2026-11-27, benchmark_run.log, demo_hac.json, demo_position.json, benchmark.png, benchmark_traces.npz, Mốc 4 · Benchmark, Benchmark độc lập trong MuJoCo (+3 more)

### Community 70 - "hac extended video manifest.json"
Cohesion: 0.20
Nodes (9): clips, combined, combined_sha256, controller_lock, fps, height, playback, runs_sha256 (+1 more)

### Community 71 - "Tối ưu bằng tìm kiếm"
Cohesion: 0.20
Nodes (10): Bài báo DE của Storn và Price, preflight_initial.json, benchmark.json, comparison.png, demo_cartesian_5kg.json, locked.json, preflight.json, traces.npz (+2 more)

### Community 72 - "Tuning lại mặt luật HAC"
Cohesion: 0.20
Nodes (10): pilot_checkpoint.json, selection_initial.json, benchmark.json, comparison.png, demo_cartesian_5kg.json, focused_tests.log, locked.json, preflight.json (+2 more)

### Community 75 - "Bản đồ tải–tầm với và"
Cohesion: 0.22
Nodes (9): Bản đồ tải–tầm với và số 8 trong ngân sách mômen · 2026-11-28, benchmark.json, figure_eight.npz, figure_eight.png, search.json, so_8_trong_ngan_sach_momen.mp4, verification.json, workspace.npz (+1 more)

### Community 76 - "Gắp–đặt MoveIt MuJoCo với servo"
Cohesion: 0.22
Nodes (9): Gắp–đặt MoveIt/MuJoCo với servo góc và HAC DE · 2026-11-28, moveit_attempt1.log, gap_dat_servo_va_hac.mp4, grasp_request.json, moveit_plans.json, moveit_server.log, pick_place.json, pick_place.npz (+1 more)

### Community 77 - "B601RsIntrinsics"
Cohesion: 0.22
Nodes (9): B601RsIntrinsics, coeffs, cx, cy, depth_scale_m, fx, fy, height (+1 more)

### Community 78 - "Cấu trúc repo"
Cohesion: 0.22
Nodes (9): Cấu trúc repo, b601, configs, docs, models, native, ros2, tests (+1 more)

### Community 79 - "03. Ba Đề xuất Bài"
Cohesion: 0.44
Nodes (9): 1. Tên đề tài dự kiến & Câu hỏi nghiên cứu, 2. Đóng góp cốt lõi (Novelty — Chuẩn phong cách Reviewer), 3. Tại sao bộ phần cứng reBot-DevArm B601-DM + D435i + D405 là THIẾT YẾU?, 4. Rủi ro kỹ thuật & Cách khắc phục, Bảng Chấm điểm Tổng hợp & Lựa chọn Chiến lược, 03. Ba Đề xuất Bài báo Khoa học & Phản biện Kiểu Reviewer (ICRA / IEEE RA-L / CoRL), Ý tưởng #1 (Đề xuất Mũi nhọn): Visuo-Geometric & Sensorless Compliance VLA, Ý tưởng #2: Coarse-to-Fine 3D Spatial VLA với Few-Shot Geometry Augmentation (+1 more)

### Community 82 - "Bảng điều khiển desktop và"
Cohesion: 0.25
Nodes (8): Bảng điều khiển desktop và MoveIt · 2026-11-27, demo-1795798301566728135.log, ros-1795798549128944927.log, ros-build-final.log, ros-build.log, ros-plan-execute.log, ros-rviz-final.log, ros-e2e.log

### Community 83 - "HAC DE trên ba quỹ"
Cohesion: 0.25
Nodes (8): HAC DE trên ba quỹ đạo dài · 2026-11-28, preflight_initial.log, benchmark.json, boundaries.png, HAC_B601_RS_extended.pdf, preflight.json, traces.npz, verification.log

### Community 84 - "So sánh phản hồi HAC,"
Cohesion: 0.25
Nodes (8): Mamdani và Assilian, 1975, traces.npz, tuning.log, benchmark.json, comparison.png, locked.json, tests.log, So sánh phản hồi HAC, PID và Mamdani · 2026-11-28

### Community 85 - "reBot Arm B601-RS · Điều"
Cohesion: 0.25
Nodes (8): Bảng điều khiển desktop và MoveIt · 2026-11-27, Bố cục repo cho GitHub · 2026-11-29, docs/guides, docs/simulation, ros-e2e.log, reBot Arm B601-RS · Điều khiển HAC trong MuJoCo, Giao diện quỹ đạo chung của HAC mômen và servo góc, gap_dat_frame.png

### Community 86 - "RsHandle"
Cohesion: 0.29
Nodes (6): RsHandle, align, depth_scale_m, height, pipe, width

### Community 87 - "3D Gaussian Splatting, 3DV Tutorial"
Cohesion: 0.25
Nodes (8): 3D Gaussian splatting, 3D Gaussian Splatting, 3DV Tutorial, Gaussian densification, Volume splatting, 3D Gaussian splatting, 3D Gaussian Splatting and Representing Digital Humans with 3DGS, Digital human representation, FLAME head model

### Community 88 - "Computer Vision Lecture 1 –"
Cohesion: 0.25
Nodes (8): Computer Vision Lecture 1 – Introduction, Tübingen, Neural radiance fields, Perception and measurement, Visual recognition, 3D Representations, Lecture 12 continuation on implicit functions, Implicit surface functions, Mesh versus volume rendering, Neural radiance fields

### Community 89 - "Generative Adversarial Networks and Probabilistic"
Cohesion: 0.25
Nodes (8): Diffusion models, Generative adversarial networks, Generative Adversarial Networks and Probabilistic Graphical Models, Probabilistic graphical models, Classifier-free guidance, Generative adversarial networks, Generative Models Part 2, Stanford CS231n Lecture 14, Latent diffusion models

### Community 90 - "Epipolar Geometry, Photogrammetry and 3D"
Cohesion: 0.25
Nodes (8): Epipolar constraint, Epipolar Geometry, Photogrammetry and 3D Computer Vision, Essential matrix, Fundamental matrix, Epipolar Geometry, CS 4391, Epipolar lines, Fundamental matrix, Stereo vision

### Community 91 - "1.2. Đặc tả Từng Module,"
Cohesion: 0.25
Nodes (8): 1.1. Sơ đồ Luồng Dữ liệu & Tần số Thực thi, 1.2. Đặc tả Từng Module, Kích thước Tensor & Tần số, 1. Kiến trúc Hệ thống Hoàn chỉnh, Action–Impedance Flow-Matching Expert, Dual-Scale 3D Encoder, MIT Impedance Low-Level Loop, Sensorless Wrench Observer, VLM Semantic Backbone

### Community 92 - "Lecture 15: Deep Generative Models"
Cohesion: 0.25
Nodes (8): Generative adversarial networks, Latent diffusion models, Lecture 15: Deep Generative Models (GANs and diffusion), Rectified flow and flow matching, Evidence lower bound, Lecture 15: Deep Generative Models (autoencoders), Taxonomy of generative models, Variational autoencoders

### Community 93 - "Lecture 18: Reinforcement Learning"
Cohesion: 0.25
Nodes (8): Bellman equation, Deep Q-learning with experience replay, Lecture 18: Reinforcement Learning, Markov decision process, Lecture 19: Vision-Language-Action Models, Pi-Zero by Physical Intelligence, Real-world robot learning evaluation, Supervised state-action learning

### Community 96 - "mj camera optical matrix"
Cohesion: 0.48
Nodes (3): _mj_camera_optical_matrix(), mujoco_camera_extrinsics(), mujoco_camera_intrinsics()

### Community 97 - "M09 · Benchmark tải độc"
Cohesion: 0.29
Nodes (7): M09 · Benchmark tải độc lập và kiểm tra vết · 2026-11-27, benchmark.json, benchmark.log, demo_cartesian_5kg.json, load_changes.png, simulation_tests.log, verification.json

### Community 98 - "Bản đồ tải–tầm với và"
Cohesion: 0.29
Nodes (7): Bản đồ tải–tầm với và số 8 trong ngân sách mômen · 2026-11-28, benchmark.json, figure_eight.png, so_8_trong_ngan_sach_momen.mp4, verification.json, workspace.json, workspace.png

### Community 99 - "Gắp–đặt MoveIt MuJoCo với servo"
Cohesion: 0.29
Nodes (7): Gắp–đặt MoveIt/MuJoCo với servo góc và HAC DE · 2026-11-28, gap_dat_servo_va_hac.mp4, moveit_plans.json, moveit_server.log, pick_place.json, pick_place.png, tests.log

### Community 100 - "So sánh HAC, PID và"
Cohesion: 0.29
Nodes (7): tuning.log, benchmark.json, comparison.png, diagnostic.json, locked.json, tests.log, So sánh HAC, PID và Mamdani trong MuJoCo · 2026-11-28

### Community 101 - "Python simulation dependencies"
Cohesion: 0.29
Nodes (7): Python simulation dependencies, matplotlib==3.11.2, mujoco==4.0.1, numpy==2.5.5, pin==4.1.0, pytest==9.2.0, scipy==1.18.1

### Community 102 - "01. Tổng hợp Tài liệu"
Cohesion: 0.29
Nodes (7): 2. Khoảng trống Lớn nhất của SOTA VLA (2025–2026) & Đề xuất Số 1, Ba Đề xuất & Lựa chọn Tối ưu (03_three_proposals_review.md), 1.1. Thông số phần cứng Robot & Cảm biến, 1.2. Tài nguyên tính toán & Ràng buộc "Cứng" (từ cấu hình PC.jpg), 1. Hồ sơ Phần cứng & Tài nguyên Tính toán (Đã xác minh từ Workspace), 01. Tổng hợp Tài liệu Đầu vào, Phần cứng & SOTA VLA (2024–2026), robot_B601.pdf

### Community 103 - "Lưu trữ thí nghiệm B601-RS"
Cohesion: 0.33
Nodes (6): archive, archive/artifacts, artifacts, Lưu trữ thí nghiệm B601-RS, artifacts, Dọn dữ liệu thí nghiệm trong repo · 2026-11-28

### Community 105 - "Quỹ đạo dài ở tầm"
Cohesion: 0.33
Nodes (6): Quỹ đạo dài ở tầm xa và gần biên · 2026-11-28, benchmark.json, boundaries.png, HAC_B601_RS_extended_LaTeX.zip, HAC_B601_RS_extended.pdf, HAC_B601_RS_extended.mp4

### Community 106 - "B601RsDeviceInfo"
Cohesion: 0.33
Nodes (6): B601RsDeviceInfo, firmware, name, product_line, serial, usb_type

### Community 107 - "Baseline HAC demonstration playlist"
Cohesion: 0.40
Nodes (5): Baseline HAC demonstration playlist, 01_khop_5kg.mp4, 02_cartesian_5kg.mp4, 03_buoc_muot_5kg.mp4, 04_doi_tai_2p5_den_5kg.mp4

### Community 108 - "Kiểm tra co giãn GUI,"
Cohesion: 0.40
Nodes (5): Kiểm tra co giãn GUI, ghi CSV và đồ thị · 2026-11-28, telemetry-reset-check.csv, demo-ui-check.csv, telemetry-plots-check.png, telemetry-ui-check.csv

### Community 109 - "Đồng bộ app, RViz và"
Cohesion: 0.40
Nodes (5): ros-1795800013286154145.log, ros-1795800234914200742.log, shared-rviz-check.json, shared-rviz-telemetry.csv, Đồng bộ app, RViz và MuJoCo · 2026-11-28

### Community 111 - "VLA lecture resource links"
Cohesion: 0.40
Nodes (5): VLA lecture resource links, rpg.ifi.uzh.ch, uni-tuebingen.de, 2.2. Bài giảng & Tài liệu Nền tảng (Shared/, References/, video_yt_list.txt), 19. Vision-Language-Action (VLA) Models.pdf

### Community 112 - "Extended HAC demonstration playlist"
Cohesion: 0.50
Nodes (4): Extended HAC demonstration playlist, 01_so_8_quyet_xa.mp4, 02_quet_sat_bien_j1.mp4, 03_doi_tai_sat_bien_momen.mp4

### Community 113 - "make segments"
Cohesion: 0.67
Nodes (3): make_segments(), hold(), vertical_segment()

### Community 114 - "M02a · Pilot cấu trúc"
Cohesion: 0.50
Nodes (4): M02a · Pilot cấu trúc phản hồi · 2026-11-27, pilot_final_domains.json, pilot_initial.json, pilot_torque_feedback.json

### Community 115 - "Mốc 12 · Bộ quan"
Cohesion: 0.50
Nodes (4): Mốc 12 · Bộ quan sát tải chống tiếp xúc/jitter & lớp nhiễu Sim-to-Real · 2026-11-29, PayloadObserver với bước dt biến thiên, contact_observer.png, observer_contact_jitter.json

### Community 116 - "Hedge-Algebra-Based Joint Control of a"
Cohesion: 0.50
Nodes (4): Gravity compensation, Hedge-Algebra-Based Joint Control of a ReactorX-150 Manipulator for Tube-to-Rack Handling in a Two-Layer ROS 2 Architecture, Hedge-algebra joint control, ROS 2 task and control layers

### Community 117 - "Real-time constraint-based planning and control"
Cohesion: 0.50
Nodes (4): Explicit reference governor, Rapidly-exploring random tree, Real-time constraint-based planning and control of robotic manipulators for safe human–robot collaboration, Reference selector

### Community 118 - "NVP-HRI: Zero shot natural voice"
Cohesion: 0.50
Nodes (4): Control syntax for LLM commands, Deictic posture, NVP-HRI: Zero shot natural voice and posture-based human–robot interaction via large language model, Segment Anything Model

### Community 119 - "Effects of Human-Like Characteristics in"
Cohesion: 0.50
Nodes (4): Effects of Human-Like Characteristics in Sampling-Based Motion Planning on the Legibility of Robot Arm Motions, Human-likeness function, Motion legibility, User study of motion legibility

### Community 120 - "Open X-Embodiment: Robotic Learning Datasets"
Cohesion: 0.50
Nodes (4): Cross-embodiment dataset, Open X-Embodiment: Robotic Learning Datasets and RT-X Models, RT-1-X policy, RT-2-X policy

### Community 121 - "Camera Calibration, Vision Algorithms for"
Cohesion: 0.50
Nodes (4): Camera Calibration, Vision Algorithms for Mobile Robotics Lecture 03, Direct linear transformation, Perspective-n-point, Zhang camera calibration

### Community 122 - "Point Feature Detection and Matching,"
Cohesion: 0.50
Nodes (4): Harris corner detector, Keypoint repeatability, Point Feature Detection and Matching, Part 1, Structure tensor

### Community 123 - "Computer Graphics 10 – Kinematics"
Cohesion: 0.50
Nodes (4): Computer Graphics 10 – Kinematics & Animation, Forward kinematics, Inverse kinematics, Keyframe animation

### Community 124 - "Triangulation, Carnegie Mellon 16-385"
Cohesion: 0.50
Nodes (4): Camera projection matrix, Linear triangulation equations, Total least squares, Triangulation, Carnegie Mellon 16-385

### Community 125 - "Computer Graphics 9 – Orientation"
Cohesion: 0.50
Nodes (4): Computer Graphics 9 – Orientation & Rotation, Euler angles, Orientation interpolation, Quaternions

### Community 126 - "Reinforcement Learning, Stanford CS231n Lecture"
Cohesion: 0.50
Nodes (4): Deep Q-network, Markov decision process, Policy gradients, Reinforcement Learning, Stanford CS231n Lecture 14 (2017)

### Community 127 - "Computer Vision Lecture 2 –"
Cohesion: 0.50
Nodes (4): Computer Vision Lecture 2 – Image Formation, Gamma compression, Pinhole camera model, Scaled orthographic projection

### Community 128 - "RANSAC, CS4501 Introduction to Computer"
Cohesion: 0.50
Nodes (4): Hough transform, Random sample consensus, RANSAC, CS4501 Introduction to Computer Vision, Robust model fitting

### Community 129 - "Multi-View Stereo, Lecture 20"
Cohesion: 0.50
Nodes (4): Multi-view stereo depth estimation, Multi-View Stereo, Lecture 20, Plane-sweep stereo, Signed distance function

### Community 130 - "Generative Models Part 1, Stanford"
Cohesion: 0.50
Nodes (4): Autoregressive image models, Generative Models Part 1, Stanford CS231n Lecture 13, PixelCNN, Variational autoencoders

### Community 131 - "3D Vision, Stanford CS231n Lecture"
Cohesion: 0.50
Nodes (4): 3D Vision, Stanford CS231n Lecture 16, Implicit shape functions, Triangle mesh prediction, Voxel representation

### Community 132 - "Robot Learning, Stanford CS231n Lecture"
Cohesion: 0.50
Nodes (4): Embodied robot vision, Imitation learning, Model-free reinforcement learning, Robot Learning, Stanford CS231n Lecture 17

### Community 133 - "Phần Phản biện Đóng vai"
Cohesion: 0.50
Nodes (4): Phần Phản biện Đóng vai Reviewer Khó tính (ICRA / CoRL / RA-L), Đánh giá Ý tưởng #1 (GeoComp-VLA), Đánh giá Ý tưởng #2 (Wrist3D-VLA), Đánh giá Ý tưởng #3 (SafeRecover-VLA)

### Community 134 - "Seeed reBot Arm B601-DM industrial"
Cohesion: 0.50
Nodes (4): B601-DM 1.5 kg rated payload and ±0.2 mm repeatability, B601-DM hardware, CAD, BOM and software, Seeed reBot Arm B601-DM industrial product datasheet, SenseCraft Robotics guided setup and training

### Community 135 - "Neural Networks, Introduction to Computer"
Cohesion: 0.50
Nodes (4): Convolution layer, Convolutional neural networks, Multilayer perceptrons, Neural Networks, Introduction to Computer Vision Lecture 11

### Community 136 - "3D Representations, Introduction to Computer"
Cohesion: 0.50
Nodes (4): 3D Representations, Introduction to Computer Vision Lecture 12, PointNet, Triangle meshes, Voxel octrees

### Community 137 - "Lecture 17: Robot Kinematics"
Cohesion: 0.50
Nodes (4): Forward and inverse kinematics, Lecture 17: Robot Kinematics, Optimization-based inverse kinematics, Rotation representations

### Community 138 - "Thay thế mô hình IntelRealsense"
Cohesion: 0.67
Nodes (3): models/upstream/hardware/B601_Data_Gripper_AS5048A/STEP_Tung_Part, IntelRealsense_D435_Multibody.STEP, Thay thế mô hình IntelRealsense_D435_Multibody.STEP vào tay thu dữ liệu AS5048A · 2026-11-29

### Community 139 - "M07 · Kiểm tra scene"
Cohesion: 0.67
Nodes (3): M07 · Kiểm tra scene gắp cho VLA · 2026-11-27, vla_scene_preview.png, vla_scene_smoke.json

### Community 140 - "M08 · Tuning trực tiếp"
Cohesion: 0.67
Nodes (3): M08 · Tuning trực tiếp nhãn luật thích nghi · 2026-11-27, locked.json, tuning.log

### Community 141 - "M13 · Khép vòng RGB-D"
Cohesion: 0.67
Nodes (3): M13 · Khép vòng RGB-D D435i + D405, Hand-Eye & Nhận thức 3D · 2026-11-29, hand_eye_sim_check.json, perception_audit.json

### Community 142 - "M15 · Ma trận Sim-to-Real"
Cohesion: 0.67
Nodes (3): M15 · Ma trận Sim-to-Real Domain Randomization T8 · 2026-11-29, domain_randomization.json, domain_randomization.png

### Community 143 - "Đồng bộ app, RViz và"
Cohesion: 0.67
Nodes (3): shared-rviz-check.json, shared-rviz-telemetry.csv, Đồng bộ app, RViz và MuJoCo · 2026-11-28

## Knowledge Gaps
- **646 isolated node(s):** `index`, `fraction`, `index`, `fraction`, `damping` (+641 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 985 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **15 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Trạng thái dự án B601-RS` connect `Các mốc thực nghiệm` to `Cấu hình và CAN ảo`, `Luật HAC thích nghi`, `Tác vụ thao tác T1–T7`, `Nhận thức RGB-D`, `Đồng bộ app, RViz và`, `Camera RealSense thật`, `HAL và chuẩn bị phần cứng`, `Control Studio và bảng điều khiển`, `hac report video manifest.json`, `native rt.py`, `Mốc 16 · Control Studio,`, `Workflow phát triển B601-RS`, `Tài liệu kỹ thuật`, `Nguồn và mô hình B601-RS`, `M04 · Benchmark độc lập`, `Tuning lại mặt luật HAC`, `reBot Arm B601-RS · Điều`, `Bản đồ tải–tầm với và`, `Gắp–đặt MoveIt MuJoCo với servo`, `So sánh HAC, PID và`, `Lưu trữ thí nghiệm B601-RS`, `Quỹ đạo dài ở tầm`, `Mốc 12 · Bộ quan`?**
  _High betweenness centrality (0.092) - this node is a cross-community bridge._
- **Are the 19 inferred relationships involving `HardwareSession` (e.g. with `DualCameraConfig` and `CanFrame`) actually correct?**
  _`HardwareSession` has 19 INFERRED edges - model-reasoned connections that need verification._
- **What connects `index`, `fraction`, `index` to the rest of the system?**
  _646 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Kịch bản kiểm thử MuJoCo` be split into smaller, more focused modules?**
  _Cohesion score 0.06398390342052314 - nodes in this community are weakly interconnected._
- **Why does `Nhật ký thí nghiệm` connect `Nhật ký kiểm thử B601` to `Kịch bản kiểm thử MuJoCo`, `Đồ thị luật HAC`, `Cấu hình và CAN ảo`, `Luật HAC thích nghi`, `Tác vụ thao tác T1–T7`, `Thay thế mô hình IntelRealsense`, `M07 · Kiểm tra scene`, `M08 · Tuning trực tiếp`, `M13 · Khép vòng RGB-D`, `M15 · Ma trận Sim-to-Real`, `Các mốc thực nghiệm`, `Kiểm tra thiết bị RGB-D`, `HAL và chuẩn bị phần cứng`, `Control Studio và bảng điều khiển`, `hac report video manifest.json`, `hac rt.cpp`, `Workflow phát triển B601-RS`, `Tài liệu kỹ thuật`, `Tuning lại sáu mặt luật`, `Chuẩn bị Giai đoạn A`, `can audit.py`, `Nguồn và mô hình B601-RS`, `M04 · Benchmark độc lập`, `Tối ưu bằng tìm kiếm`, `Bản đồ tải–tầm với và`, `Gắp–đặt MoveIt MuJoCo với servo`, `Bảng điều khiển desktop và`, `HAC DE trên ba quỹ`, `So sánh phản hồi HAC,`, `M09 · Benchmark tải độc`, `Lưu trữ thí nghiệm B601-RS`, `Kiểm tra co giãn GUI,`, `Đồng bộ app, RViz và`, `M02a · Pilot cấu trúc`?**
  _High betweenness centrality (0.055) - this node is a cross-community bridge._
- **Are the 14 inferred relationships involving `Desktop` (e.g. with `HardwareSession` and `MuJoCoSimSession`) actually correct?**
  _`Desktop` has 14 INFERRED edges - model-reasoned connections that need verification._
- **Should `Dựng video và quỹ đạo` be split into smaller, more focused modules?**
  _Cohesion score 0.05271629778672032 - nodes in this community are weakly interconnected._
## Kiểm tra đồ thị

```text
[graphify] MultiDiGraph edge-collapse diagnostic
input: <in-memory>
input_stage: provided JSON (normal graph.json is post-build)
effective_directed: <direct-call>
nodes: 2134
unverified_code_nodes: 0
raw_edges: 6148
valid_candidate_edges: 5264
missing_endpoint_edges: 0
dangling_endpoint_edges: 884
external_reference_edges: 0
self_loop_edges: 0
exact_duplicate_edges: 0
directed_unique_endpoint_pairs: 4993
directed_same_endpoint_collapsed_edges: 271
undirected_unique_endpoint_pairs: 4992
undirected_same_endpoint_collapsed_edges: 272
same_endpoint_group_count: 265
relation_variant_groups: 240
source_file_variant_groups: 0
source_location_variant_groups: 2
context_variant_groups: 25
post_build_graph_type: Graph
post_build_edges: 5873
producer_suppression_sites: 12
producer_suppression_examples:
  - L2066 seen_ids arity=unknown
  - L2762 seen_ids arity=unknown
  - L2764 seen_doc_refs arity=unknown
  - L3390 seen_ids arity=unknown
  - L3537 seen_ids arity=unknown
  - L5834 seen_keys arity=unknown
  - L6020 seen_keys arity=unknown
  - L11049 seen_ids arity=unknown
examples:
  - b601_app_session_encode_loopback_feedback -> b601_can_transport_canframe edges=3 relations=['calls', 'references', 'uses'] locations=['L304', 'L305', 'L313'] contexts=['', 'call', 'return_type']
  - b601_hw_camera_probe_discover_devices -> b601_hw_camera_nativerealsense edges=3 relations=['calls', 'references', 'uses'] locations=['L33', 'L35'] contexts=['', 'call', 'parameter_type']
  - b601_render_hac_extended_main -> b601_render_hac_extended_main_render edges=3 relations=['calls', 'contains', 'indirect_call'] locations=['L62', 'L76', 'L77'] contexts=['', 'argument', 'call']
  - b601_render_torque_workspace_main -> b601_render_torque_workspace_main_render edges=3 relations=['calls', 'contains', 'indirect_call'] locations=['L29', 'L36', 'L37'] contexts=['', 'argument', 'call']
  - b601_sim_cameras_mujoco_camera_intrinsics -> b601_camera_config_cameraintrinsics edges=3 relations=['calls', 'references', 'uses'] locations=['L46', 'L50'] contexts=['', 'call', 'return_type']
note: normal graph.json is post-build; raw producer loss must be measured earlier.
```


## Kiểm thử truy vấn

- Cả 5.873 cạnh trong graph.json có đầu mút tồn tại. Chẩn đoán trích xuất báo 272 trường hợp có cạnh trùng cặp đầu mút được gộp khi dựng đồ thị đơn và 884 đích chưa có nút khai báo tại tầng trích xuất thô.
- Benchmark mặc định của Graphify trên bốn truy vấn ước tính 1.627 token mỗi truy vấn, so với 147.800 token với corpus tham chiếu 110.850 từ mà lệnh benchmark ghi nhận. Tỷ lệ 90,8× là ước tính của benchmark này.
- Tệp rỗng đã kiểm tra là `artifacts/socketcan_interfaces.txt`.

### PDF có trang không trích xuất được chữ

- `VLA/References/Lecture_10_3_GS_and_Humans_lecture.pdf` · 4 trang
- `VLA/References/lecture20_mvs.pdf` · 3 trang
- `VLA/References/lecture_16_sfm.pdf` · 2 trang
- `VLA/Shared/1. Introduction.pdf` · 1 trang
- `VLA/Shared/13. 3D Gaussian Splatting (3DGS).pdf` · 1 trang
- `VLA/Shared/14. Applications of 3D Computer Vision and Graphics.pdf` · 1 trang
- `VLA/Shared/16. Applications of Deep Generative Models (2).pdf` · 7 trang
- `VLA/Shared/16. Applications of Deep Generative Models.pdf` · 2 trang
- `VLA/Shared/17. Robot Kinematics.pdf` · 12 trang
- `VLA/Shared/2. Image formation.pdf` · 4 trang
- `VLA/Shared/3. 2D Features and Matching (2).pdf` · 1 trang
- `VLA/Shared/3. 2D Features and Matching.pdf` · 1 trang
- `VLA/Shared/6. Depth Estimation.pdf` · 5 trang
- `VLA/Shared/8. Structure from Motion (SfM) (2).pdf` · 1 trang
- `VLA/Shared/9. Multi-View Stereo (MVS).pdf` · 2 trang
