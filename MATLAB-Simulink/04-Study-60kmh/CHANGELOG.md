# CHANGELOG — common_blend_60kmh

개발 시점의 비교 기준은 작업 폴더의 `original_metrics`에 있던 SLX와 파라미터였다. 이 저장소에는 아래 변경이 적용된 SLX와 파라미터, 시험 실행 스크립트를 수록했다. [이전 Full Car V3](../02-Full-Car/V3)
실행 검증: MATLAB R2026a, 2026-11-28 (build → `SimulationCommand update` 통과 → 4가지 시험 실행 완료).

모델 루트 이름은 `CAE_BlendCompare_Clean` 그대로 유지. 아래 경로의 `M/`은 이 루트를 뜻한다.

---

## 1. Simulink 블록 변경

### 1.1 Model A 후륜 Blending에 공통 성형·예측 구조 추가 (RL, RR 동일)

대상 서브시스템
- `M/A_Vehicle/Controller/RL_Budget_and_Blend`
- `M/A_Vehicle/Controller/RR_Budget_and_Blend`

추가 블록 (B의 같은 위치 블록을 `add_block`으로 복사 → 블록 종류·기본 설정 동일, 이름만 유압에 맞게 일반화)

| A에 추가된 블록 | 원본 B 블록 | 종류 | 파라미터 (변경 후) |
|---|---|---|---|
| `Blend_enabled` | `EMB_blend_enabled` | Constant | `P.blend_active` |
| `Friction_torque_rate_Nmps` | `EMB_torque_rate_Nmps` | Transfer Fcn | `[1 0] / [P.blend_rate_filter_s 1]` |
| `Motor_lag_compensation_Nm` | 동일 | Gain | `P.blend_regen_lead_active_s` |
| `Limit_apply_lead_Nm` | 동일 | Saturation | `[0, P.blend_max_lead_Nm]` |
| `Predicted_friction_torque_Nm` | `Predicted_EMB_torque_Nm` | Sum (++) | — |
| `Smooth_friction_apply_Nm` | `Smooth_EMB_apply_Nm` | Transfer Fcn | `1 / [P.blend_tau_s^2 2*P.blend_tau_s 1]` |
| `Honor_current_friction_limit_Nm` | 동일 | MinMax (min) | — |
| `Use_shaped_blend` | `Use_EMB_shaped_blend` | Switch (u2 ~= 0) | — |

삭제된 연결 (A만 해당)
- `Tf_actual/1 → Regen_residual/2`
- `Positive_friction/1 → Standstill_hold/3`

추가된 연결 (B의 연결 구조와 동일)
- `Tf_actual → Predicted_friction_torque_Nm/1`, `Tf_actual → Friction_torque_rate_Nmps`
- `Friction_torque_rate_Nmps → Motor_lag_compensation_Nm → Limit_apply_lead_Nm → Predicted_friction_torque_Nm/2`
- `Predicted_friction_torque_Nm → Regen_residual/2`
- `Positive_friction → Smooth_friction_apply_Nm → Honor_current_friction_limit_Nm/1`, `Positive_friction → Honor_current_friction_limit_Nm/2`
- `Honor_current_friction_limit_Nm → Use_shaped_blend/1`, `Blend_enabled → Use_shaped_blend/2`, `Positive_friction → Use_shaped_blend/3`
- `Use_shaped_blend → Standstill_hold/3`

배치만 변경 (연결 동일, 다시 그림): `Hold_capacity`, `stop`, `Standstill_hold`, `Tf_command` 위치를 오른쪽으로 이동.

변경 전후 수식 (A 후륜, 바퀴당)

| 항목 | 변경 전 (A) | 변경 후 (A = B) |
|---|---|---|
| 마찰 요구 | `Tf_ref = sat(T_ABS − Tr_pred, 0, Tmax)` | 동일 |
| 마찰 지령 | `Tf_cmd = Tf_ref` | `Tf_cmd = min( Tf_ref/(0.05s+1)², Tf_ref )` (blend_active=0이면 `Tf_ref`) |
| 마찰토크 예측 | 없음 (`Tf_actual` 그대로) | `Tf_pred = Tf_act + sat( 0.025 · s/(0.01s+1) · Tf_act, 0, 25 )` |
| 회생 지령 | `Tr_cmd = min( γ(r·ω)·Tr_nom, max(0, T_ABS − Tf_act) )` | `Tr_cmd = min( γ(r·ω)·Tr_nom, max(0, T_ABS − Tf_pred) )` |
| 속도 선행 | `v_pred = v + a·0.12` (`P.preview_time`) | `v_pred = v + a·0.18` (`P.blend_preview_active_s`) |
| 정차 유지 | `stop ? P.hold_Nm : Tf_cmd` | 동일 |

검증: 저장된 SLX를 압축 해제해 A/B의 `RL/RR/FL/FR_Budget_and_Blend`를 비교한 결과, 블록 종류·파라미터·연결이 위 이름 대응을 제외하고 완전히 동일함 (ABS 하위 서브시스템은 의도적으로 다름).

### 1.2 Model B 후륜 Blending 블록 — 파라미터 이름만 공통화 (값 동일)

대상: `M/B_Vehicle/Controller/RL_Budget_and_Blend`, `M/B_Vehicle/Controller/RR_Budget_and_Blend`

| 블록 | 파라미터 | 변경 전 | 변경 후 |
|---|---|---|---|
| `EMB_blend_enabled` | Value | `P.emb_blend_active` | `P.blend_active` |
| `EMB_torque_rate_Nmps` | Denominator | `[P.emb_rate_filter_s 1]` | `[P.blend_rate_filter_s 1]` |
| `Motor_lag_compensation_Nm` | Gain | `P.emb_regen_lead_active_s` | `P.blend_regen_lead_active_s` |
| `Limit_apply_lead_Nm` | UpperLimit | `P.emb_max_lead_Nm` | `P.blend_max_lead_Nm` |
| `Smooth_EMB_apply_Nm` | Denominator | `[P.emb_blend_tau_s^2 2*P.emb_blend_tau_s 1]` | `[P.blend_tau_s^2 2*P.blend_tau_s 1]` |
| `Predict_delta_v` | Gain | `P.emb_preview_active_s` | `P.blend_preview_active_s` |

B의 블록 이름은 기존대로 유지. 수식 변화 없음. 실제 동작 변화는 활성 조건뿐 (2.2 참조): 기존에는 μ=0.9에서만 켜졌으나 이제 μ=0.2에서도 켜진다.

### 1.3 Model A 후륜 `Predict_delta_v`

| 블록 | 파라미터 | 변경 전 | 변경 후 |
|---|---|---|---|
| `M/A_Vehicle/Controller/RL_Budget_and_Blend/Predict_delta_v` | Gain | `P.preview_time` (0.12 s) | `P.blend_preview_active_s` (0.18 s) |
| `M/A_Vehicle/Controller/RR_Budget_and_Blend/Predict_delta_v` | Gain | `P.preview_time` | `P.blend_preview_active_s` |

### 1.4 검증용 신호 로깅 추가 (수식 변화 없음, `BlendSignals`에 기록)

| 로깅 이름 | 출력 포트 |
|---|---|
| `{A,B}_{FL,FR}_Budget` | `M/{A,B}_Vehicle/Controller/{FL,FR}_Budget_and_Blend/ABS` 출력 1 (ABS 허용토크). RL/RR은 기존 `*_RL_Budget`, `*_RR_Budget` 사용 |
| `{A,B}_{RL,RR}_TfRef` | `…/{RL,RR}_Budget_and_Blend/Positive_friction` |
| `{A,B}_{RL,RR}_TfFilt` | `…/Smooth_friction_apply_Nm` (A), `…/Smooth_EMB_apply_Nm` (B) |
| `{A,B}_{RL,RR}_TfShaped` | `…/Use_shaped_blend` (A), `…/Use_EMB_shaped_blend` (B) |
| `{A,B}_{RL,RR}_TfPred` | `…/Predicted_friction_torque_Nm` (A), `…/Predicted_EMB_torque_Nm` (B) |
| `{A,B}_{RL,RR}_TrCmd` | `…/Regen_ceiling` (바퀴당 회생 지령, 좌우 공유 전) |

### 1.5 모델 StopFcn

- `max(P.preview_time,P.emb_preview_active_s)` → `max(P.preview_time,P.blend_preview_active_s)` (그림 표시 범위 계산에만 쓰임).
- InitFcn과 그 밖의 모델 설정(ode4, 고정 간격 `P.plant_dt`, StopTime `P.stop_time`)은 변경 없음.

### 1.6 변경하지 않은 부분

차량 질량·무게중심·축거·바퀴 관성, Wheel Dynamics, Burckhardt 타이어, 하중이동, 유압 액추에이터, EMB Clamp_Servo / Electric_Motor / Screw_and_Contact, Rule-based ABS, Continuous slip PI ABS (게인·작동/해제 기준 포함), 회생모터 1차 응답 `1/(0.025s+1)`, 축 회생 변화율 제한 8000 N·m/s, 안전 상한 `Rear_axle_safety_ceiling_Nm`, 좌우 공통 회생 `Shared_now_per_wheel_Nm = min(RL,RR)`, 배터리·SOC, Measurements, 전륜 `FL/FR_Budget_and_Blend` (전륜은 회생이 없어 Blending 대상이 아님 — 원본 B도 전륜에는 성형이 없다), Results_and_Scopes.

---

## 2. 파라미터 파일 `brake_compare_parameters.m`

### 2.1 시험 조건 (시험 2)

| 파라미터 | 변경 전 | 변경 후 |
|---|---|---|
| `P.test_v0` | `[50 30]/3.6` | `[50 60]/3.6` → 시험 2 초기 속도 60 km/h |
| `P.test_decel` | `[0.8 1.8]` | `[0.8 4.0]` → 목표 감속도 4.0 m/s² |
| `P.stop_time` (시험 2) | 12 s | μ≥0.5: 12 s, μ<0.5: 18 s (`P.test2_duration_by_mu = [12 18]`) |
| `P.road_mu` | 0.9 고정 | 기본 0.9, `BC_CASE.road_mu`로 덮어쓰기 가능 |
| `P.low_mu_validation` | false | 기본 false, `BC_CASE`로 덮어쓰기 가능 (기능 유지) |

바퀴 초기 각속도 `P.v0/P.r_w`와 차속 초기값 `P.v0`는 원래 SLX가 `P.v0`를 참조하므로 자동으로 52.08 rad/s, 16.67 m/s가 됨 (블록 변경 불필요).

### 2.2 Blending 파라미터 (EMB 전용 → A/B 공통)

| 변경 전 | 변경 후 | 값 |
|---|---|---|
| `P.emb_blend_enabled` | `P.blend_enabled` | true |
| `P.emb_blend_tau_s` | `P.blend_tau_s` | 0.05 s |
| `P.emb_preview_s` | `P.blend_preview_s` | 0.18 s |
| `P.emb_rate_filter_s` | `P.blend_rate_filter_s` | 0.010 s |
| `P.emb_max_lead_Nm` | `P.blend_max_lead_Nm` | 25 N·m |
| `P.emb_regen_lead_active_s` | `P.blend_regen_lead_active_s` | `blend_active × P.regen_tau` = 0.025 s |
| `P.emb_preview_active_s` | `P.blend_preview_active_s` | 활성 0.18 s / 비활성 `P.preview_time` 0.12 s |
| `P.emb_blend_active = enabled && test==2 && ~low_mu_validation && road_mu==0.9` | `P.blend_active = P.blend_enabled && P.test==2` | — |

활성 조건에서 `road_mu==0.9`와 `~low_mu_validation`을 뺀 것이 이번 요청("μ=0.9와 0.2 모두 활성")에 따른 핵심 변경. `P.regen_tau = 0.025`는 그대로.

### 2.3 일괄 실행 연동 (신규)

- base workspace 구조체 `BC_CASE`(있을 때만)로 `road_mu, low_mu_validation, blend_enabled, export_enabled, open_scope, stop_time`을 덮어쓴다. `BC_CASE`가 없으면(SLX Run 버튼) 기본값 사용. `run_all_cases.m`이 끝날 때 `BC_CASE`를 지운다.
- 로컬 함수 `case_value` 추가. 시작 부분의 입력 점검(assert) 2줄 추가.
- `low_speed_report/plot_transition`의 `P.emb_preview_active_s` → `P.blend_preview_active_s`.

### 2.4 변경하지 않은 파라미터

차량·타이어·ABS(`lambda_target`, `abs_kp`, `abs_ki`, `rule_*`, `v_abs_off`)·유압·EMB·회생(`axle_regen_max`, `regen_tau`, `axle_regen_slew`, `charge_W`, `traction_reserve`, `fade_start`, `fade_end`)·배터리(`soc0` 0.5)·기준 생성(`stop_gain`, `jerk_limit`, `reference_tau`)·적분 간격 등 나머지 값은 모두 원본과 같다.

---

## 3. 실행 중 발견 사항 (수정하지 않음, 원인만 기록)

1. 정차 직전 저크 약 7 m/s³ (μ=0.9, A/B 공통): 정지 기준 `dref = min(dnom, P.stop_gain·v)`가 저크 제한기(`Test_Input/Jerk_limit`) 뒤에 있어서, v < 2 m/s부터 목표 감속도 자체가 `stop_gain·a ≈ 2×4 = 8 m/s³`로 떨어진다. 기존 1.8 m/s² 시험에서는 3.6 m/s³로 `P.jerk_limit`(4) 안이었다. 이것은 기준 생성기 설계에서 나오는 결과이고 Blending 오류가 아니며, 지시에 따라 제어 파라미터는 바꾸지 않았다.
2. B 전륜 해제 순간 스파이크 (μ=0.9, t≈5.545 s): 전륜 요구가 0이 될 때 EMB 압착력이 패드 간극 쪽으로 약 10 ms 만에 빠지면서 전륜 토크가 약 42 N·m에서 0이 된다. 전륜은 Blending 대상이 아니며 EMB 서보의 물리 특성이다.
3. 저마찰 ABS 해제 (μ=0.2, A/B 공통): 차속이 `P.v_abs_off = 1.5 m/s` 아래로 내려가면 ABS가 꺼지면서 허용토크가 즉시 운전자 요구로 돌아가고, 전륜이 약 0.6 s 잠긴다(slip=1). 이후 다시 접지하면서 저크가 생긴다 (B: +11 / −8 m/s³). 기존 ABS 작동 기준이므로 바꾸지 않았다.
4. 위 3건 모두 Blending 블록 자체의 오류나 불안정이 아니므로 모델은 수정하지 않았다. 개선이 필요하면 ① Soft_stop 뒤 저크 제한, ② ABS 해제 시 허용토크 램프 복귀를 별도 검토 항목으로 둔다.
