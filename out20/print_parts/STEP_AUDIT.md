# STEP 솔리드 점검

`print_tests/tools/step_audit.py` 가 쓴 표(gmsh/OpenCASCADE 로 STEP 을 읽어 잼). 기준: brep = gmsh 솔리드 수, 음의 부피 0, 표면 메시 열린 모서리 0(step2stl.py 와 같은 옵션), 겹침(솔리드 합 − 합친 부피) ≤ 15 %(설계 솔리드는 보스 · 덧판 · 0.05 이음으로 원래 겹침), parts.json 부피와 솔리드 합 차 ≤ max(0.06 cm³, 1 %), 합친 뒤 한 덩어리.

다시 재기: `LD_LIBRARY_PATH=sim/tmp/glu uv run -q --no-project --python 3.12 --with gmsh --with numpy python -I print_tests/tools/step_audit.py out20/print_parts out21_arm/print_parts --md out20/print_parts/STEP_AUDIT.md`
| 부품 | brep | gmsh | 음의 부피 | 열린 모서리 | 솔리드 합 cm3 | 합친 부피 cm3 | 겹침 cm3 | parts.json cm3 | 판정 |
|---|---|---|---|---|---|---|---|---|---|
| `out20/print_parts/L_ankle_bracket.stp` | 1 | 1 | 0 | 0 | 33.01 | 33.01 | 0.00 | 33.0 | 깨끗 |
| `out20/print_parts/L_foot_sole.stp` | 1 | 1 | 0 | 0 | 67.69 | 67.69 | 0.00 | 67.7 | 깨끗 |
| `out20/print_parts/L_hip_roll_bracket.stp` | 1 | 1 | 0 | 0 | 30.15 | 30.15 | 0.00 | 30.2 | 깨끗 |
| `out20/print_parts/L_hip_yaw_bracket.stp` | 1 | 1 | 0 | 0 | 22.66 | 22.66 | 0.00 | 22.7 | 깨끗 |
| `out20/print_parts/L_shank_frame.stp` | 1 | 1 | 0 | 0 | 43.20 | 43.20 | 0.00 | 43.2 | 깨끗 |
| `out20/print_parts/L_shank_shell.stp` | 1 | 1 | 0 | 0 | 15.23 | 15.23 | 0.00 | 15.2 | 깨끗 |
| `out20/print_parts/L_thigh_frame.stp` | 1 | 1 | 0 | 0 | 36.89 | 36.89 | 0.00 | 36.9 | 깨끗 |
| `out20/print_parts/L_thigh_shell.stp` | 1 | 1 | 0 | 0 | 5.47 | 5.47 | 0.00 | 5.5 | 깨끗 |
| `out20/print_parts/R_ankle_bracket.stp` | 1 | 1 | 0 | 0 | 33.01 | 33.01 | 0.00 | 33.0 | 깨끗 |
| `out20/print_parts/R_foot_sole.stp` | 1 | 1 | 0 | 0 | 67.69 | 67.69 | 0.00 | 67.7 | 깨끗 |
| `out20/print_parts/R_hip_roll_bracket.stp` | 1 | 1 | 0 | 0 | 30.15 | 30.15 | 0.00 | 30.2 | 깨끗 |
| `out20/print_parts/R_hip_yaw_bracket.stp` | 1 | 1 | 0 | 0 | 22.66 | 22.66 | 0.00 | 22.7 | 깨끗 |
| `out20/print_parts/R_shank_frame.stp` | 1 | 1 | 0 | 0 | 43.20 | 43.20 | 0.00 | 43.2 | 깨끗 |
| `out20/print_parts/R_shank_shell.stp` | 1 | 1 | 0 | 0 | 15.23 | 15.23 | 0.00 | 15.2 | 깨끗 |
| `out20/print_parts/R_thigh_frame.stp` | 1 | 1 | 0 | 0 | 36.89 | 36.89 | 0.00 | 36.9 | 깨끗 |
| `out20/print_parts/R_thigh_shell.stp` | 1 | 1 | 0 | 0 | 5.47 | 5.47 | 0.00 | 5.5 | 깨끗 |
| `out20/print_parts/antenna_L.stp` | 1 | 1 | 0 | 0 | 2.86 | 2.86 | 0.00 | 2.9 | 깨끗 |
| `out20/print_parts/antenna_R.stp` | 1 | 1 | 0 | 0 | 2.86 | 2.86 | 0.00 | 2.9 | 깨끗 |
| `out20/print_parts/arm_L_finger_rod.stp` | 2 | 2 | 0 | 0 | 1.73 | 1.73 | 0.01 | 1.7 | 깨끗 |
| `out20/print_parts/arm_L_flap.stp` | 1 | 1 | 0 | 0 | 6.92 | 6.92 | 0.00 | 6.9 | 깨끗 |
| `out20/print_parts/arm_L_hand.stp` | 8 | 8 | 0 | 0 | 26.93 | 26.31 | 0.61 | 26.9 | 깨끗 |
| `out20/print_parts/arm_L_horn_adapter.stp` | 2 | 2 | 0 | 0 | 2.68 | 2.03 | 0.65 | 2.7 | 예외 |
| `out20/print_parts/arm_L_shell_in.stp` | 7 | 7 | 0 | 0 | 8.79 | 8.64 | 0.15 | 8.8 | 깨끗 |
| `out20/print_parts/arm_L_shell_out.stp` | 3 | 3 | 0 | 0 | 9.90 | 9.73 | 0.16 | 9.9 | 깨끗 |
| `out20/print_parts/arm_R_finger_rod.stp` | 2 | 2 | 0 | 0 | 1.73 | 1.73 | 0.01 | 1.7 | 깨끗 |
| `out20/print_parts/arm_R_flap.stp` | 1 | 1 | 0 | 0 | 6.92 | 6.92 | 0.00 | 6.9 | 깨끗 |
| `out20/print_parts/arm_R_hand.stp` | 8 | 8 | 0 | 0 | 26.93 | 26.31 | 0.61 | 26.9 | 깨끗 |
| `out20/print_parts/arm_R_horn_adapter.stp` | 2 | 2 | 0 | 0 | 2.68 | 2.03 | 0.65 | 2.7 | 예외 |
| `out20/print_parts/arm_R_shell_in.stp` | 7 | 7 | 0 | 0 | 8.79 | 8.64 | 0.15 | 8.8 | 깨끗 |
| `out20/print_parts/arm_R_shell_out.stp` | 3 | 3 | 0 | 0 | 9.90 | 9.73 | 0.16 | 9.9 | 깨끗 |
| `out20/print_parts/camera_clip.stp` | 1 | 1 | 0 | 0 | 0.49 | 0.49 | 0.00 | 0.5 | 깨끗 |
| `out20/print_parts/crest.stp` | 1 | 1 | 0 | 0 | 17.70 | 17.70 | 0.00 | 17.7 | 깨끗 |
| `out20/print_parts/ear_L.stp` | 1 | 1 | 0 | 0 | 19.06 | 19.06 | 0.00 | 19.1 | 깨끗 |
| `out20/print_parts/ear_R.stp` | 1 | 1 | 0 | 0 | 19.06 | 19.06 | 0.00 | 19.1 | 깨끗 |
| `out20/print_parts/ear_disc_L.stp` | 1 | 1 | 0 | 0 | 2.50 | 2.50 | 0.00 | 2.5 | 깨끗 |
| `out20/print_parts/ear_disc_R.stp` | 1 | 1 | 0 | 0 | 2.50 | 2.50 | 0.00 | 2.5 | 깨끗 |
| `out20/print_parts/ear_rocker.stp` | 1 | 1 | 0 | 0 | 0.33 | 0.33 | 0.00 | 0.3 | 깨끗 |
| `out20/print_parts/ear_rod.stp` | 1 | 1 | 0 | 0 | 1.49 | 1.49 | 0.00 | 1.5 | 깨끗 |
| `out20/print_parts/electronics_shelf.stp` | 1 | 1 | 0 | 0 | 30.71 | 30.71 | 0.00 | 30.7 | 깨끗 |
| `out20/print_parts/eye_L.stp` | 1 | 1 | 0 | 0 | 2.07 | 2.07 | 0.00 | 2.1 | 깨끗 |
| `out20/print_parts/eye_R.stp` | 1 | 1 | 0 | 0 | 2.63 | 2.63 | 0.00 | 2.6 | 깨끗 |
| `out20/print_parts/face_plate.stp` | 1 | 1 | 0 | 0 | 31.68 | 31.68 | 0.00 | 31.7 | 깨끗 |
| `out20/print_parts/head_back.stp` | 1 | 1 | 0 | 0 | 184.66 | 184.66 | 0.00 | 184.7 | 깨끗 |
| `out20/print_parts/head_front.stp` | 1 | 1 | 0 | 0 | 94.98 | 94.98 | 0.00 | 95.0 | 깨끗 |
| `out20/print_parts/lid.stp` | 1 | 1 | 0 | 0 | 56.38 | 56.38 | 0.00 | 56.4 | 깨끗 |
| `out20/print_parts/mouth.stp` | 1 | 1 | 0 | 0 | 0.55 | 0.55 | 0.00 | 0.6 | 깨끗 |
| `out20/print_parts/neck_yoke.stp` | 1 | 1 | 0 | 0 | 4.15 | 4.15 | 0.00 | 4.2 | 깨끗 |
| `out20/print_parts/nod_crank.stp` | 1 | 1 | 0 | 0 | 2.02 | 2.02 | 0.00 | 2.0 | 깨끗 |
| `out20/print_parts/nod_rod.stp` | 1 | 1 | 0 | 0 | 0.87 | 0.87 | 0.00 | 0.9 | 깨끗 |
| `out20/print_parts/pelvis_hatch.stp` | 1 | 1 | 0 | 0 | 15.44 | 15.44 | 0.00 | 15.4 | 깨끗 |
| `out20/print_parts/shorts.stp` | 1 | 1 | 0 | 0 | 30.83 | 30.83 | 0.00 | 30.8 | 깨끗 |
| `out20/print_parts/torso_cover_back.stp` | 1 | 1 | 0 | 0 | 54.90 | 54.90 | 0.00 | 54.9 | 깨끗 |
| `out20/print_parts/torso_cover_front.stp` | 1 | 1 | 0 | 0 | 58.16 | 58.16 | 0.00 | 58.2 | 깨끗 |
| `out20/print_parts/torso_frame.stp` | 1 | 1 | 0 | 0 | 224.75 | 224.75 | 0.00 | 224.8 | 깨끗 |
| `out21_arm/print_parts/arm_L_elbow_bracket_in.stp` | 1 | 1 | 0 | 0 | 12.05 | 12.05 | 0.00 | 12.05 | 깨끗 |
| `out21_arm/print_parts/arm_L_elbow_bracket_out.stp` | 1 | 1 | 0 | 0 | 12.26 | 12.26 | 0.00 | 12.26 | 깨끗 |
| `out21_arm/print_parts/arm_L_hand_frame.stp` | 1 | 1 | 0 | 0 | 28.00 | 28.00 | 0.00 | 28.0 | 깨끗 |
| `out21_arm/print_parts/arm_L_horn_adapter.stp` | 1 | 1 | 0 | 0 | 2.64 | 2.64 | 0.00 | 2.64 | 깨끗 |
| `out21_arm/print_parts/arm_L_upper_frame.stp` | 1 | 1 | 0 | 0 | 56.03 | 56.03 | 0.00 | 56.03 | 깨끗 |
| `out21_arm/print_parts/arm_R_elbow_bracket_in.stp` | 1 | 1 | 0 | 0 | 12.05 | 12.05 | 0.00 | 12.05 | 깨끗 |
| `out21_arm/print_parts/arm_R_elbow_bracket_out.stp` | 1 | 1 | 0 | 0 | 12.26 | 12.26 | 0.00 | 12.26 | 깨끗 |
| `out21_arm/print_parts/arm_R_hand_frame.stp` | 1 | 1 | 0 | 0 | 28.00 | 28.00 | 0.00 | 28.0 | 깨끗 |
| `out21_arm/print_parts/arm_R_horn_adapter.stp` | 1 | 1 | 0 | 0 | 2.64 | 2.64 | 0.00 | 2.64 | 깨끗 |
| `out21_arm/print_parts/arm_R_upper_frame.stp` | 1 | 1 | 0 | 0 | 56.03 | 56.03 | 0.00 | 56.03 | 깨끗 |

예외:
- `out20/print_parts/arm_L_horn_adapter.stp` 겹침 (0.65 cm3): v20 팔 옛 판 — 안 뽑음(PRINT_v2 4_팔 은 out21_arm 판). 판(3.5) 위에 원판(2)을 겹쳐 쌓은 설계라 겹침 0.65
- `out20/print_parts/arm_R_horn_adapter.stp` 겹침 (0.65 cm3): v20 팔 옛 판 — 안 뽑음(PRINT_v2 4_팔 은 out21_arm 판). 판(3.5) 위에 원판(2)을 겹쳐 쌓은 설계라 겹침 0.65
- `out20/print_parts/shorts.stp` (판정 아님) 겹침 0.6 은 플랜지 바깥 띠(2 mm 판)가 벽 1.2 mm 안으로 0.6 mm 들어간 것(의도, BODY_HEAD_PRINT_KIT 반바지 절)

부품 64개: 깨끗 62, 예외만 2, 판정 남음 0
