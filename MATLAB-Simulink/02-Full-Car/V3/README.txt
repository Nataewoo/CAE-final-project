CleanScope 회생–마찰제동 비교

CAE_BlendCompare_Clean.slx와 brake_compare_parameters.m을 같은 폴더에 두고 Run을 누릅니다.
기본값 P.test = 2는 50 km/h, 균일 노면 마찰계수 P.road_mu = 0.9에서 제동해 저속 회생–마찰 전환과 정차를 평가합니다.
P.test = 1은 기존 가속페달 해제 시험입니다.
대표 시험 B는 검증된 EMB 성형 시정수 0.05 s와 선행 보상 0.18 s를 사용합니다.
P.emb_blend_enabled = false는 같은 모델에서 수정 전 B 제어를 재현합니다.

Results_and_Scopes 첫 화면은 네 블록으로 구성됩니다.
  A_all ─┐
         ├─ Plot_Preparation ─ Final_Comparison
  B_all ─┘

Final_Comparison 하나에서 차속, 감속도, 저크, 슬립률, 회생·마찰·합산토크,
회수에너지를 봅니다. ±2 m/s³ 선은 표시용 참고값입니다.

대표 시험 평가 구간
  A/B 각각 느린 쪽 후륜 바퀴의 원주속도가 처음 5.0 m/s 이하가 되는 시각부터
  처음 1.5 m/s 이하가 되는 시각까지 평가합니다.
  정차 전후 저크는 실제 정차 판정 0.5 s 전부터 0.15 s 후까지 따로 집계합니다.
  전체 감속은 제동 입력 시작부터 정차까지입니다.
  P.results_focus는 저장 그림의 가로축 표시 범위만 선택합니다.
  'blend'는 전환 확대, 'full'은 전체 이력입니다.

실행 결과
  AB_summary.csv                 A/B 핵심 비교표. 전환 저크·감속 RMSE·토크 부족/과잉,
                                 전환과 전체 회수 Wh·마찰에너지, 정차 저크와 ABS 시간을 기록합니다.
  AB_final.png                   6개 패널 그림. 저크 패널의 점선은 A/B의 전환 경계입니다.
  AB_transition_summary.csv      전환·전체 감속·정차 전후의 상세 지표입니다.
  AB_jerk_peaks.csv               각 구간의 최대 절대 저크 시점과 실제 회생·마찰·합산 토크입니다.
  AB_friction_energy.csv          전환과 전체 감속의 바퀴별·차량 전체 마찰에너지 [J]입니다.
  AB_low_speed_transition.png    실제 회생·마찰, 요구·실제 합산 토크와 저크의 공통 시간축 그림입니다.
  raw_histories.mat, A/B_raw_history.csv, A/B_*_loads.csv에는 원본 이력이 저장됩니다.

마찰에너지는 각 바퀴의 |실제 마찰토크 × 휠 각속도|를 적분한 값입니다.
배터리 회수에너지는 보조장치 소비를 차감하기 전 배터리 측 회수량입니다.
