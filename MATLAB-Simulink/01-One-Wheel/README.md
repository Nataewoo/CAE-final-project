# CAE Project

CAE 수업 팀 프로젝트 저장소입니다. COMSOL 모델, 해석 결과, 보고서 및 발표 자료를 함께 관리합니다.

## 프로젝트 개요

- 해석 대상과 목표: 회생에너지 회수량을 고려한 회생제동–EMB 협조제어와 ABS의 단일 바퀴 감속 응답 해석
- 해석 조건: 재료 물성, 하중, 경계조건
- 결과 정리: 주요 결과, 결과 해석 및 한계

## 현재 구현과 실행

- [전체 시스템·동작별 설명 및 MATLAB 실행 방법](simulink/README.md)
- [Simulink 모델](simulink/CAE_SingleWheelBrake.slx)
- [프로젝트 개요](docs/00_project_overview.md) · [초기 모델 설계](docs/01_single_wheel_model_plan.md)
- [결과 그래프와 수치 데이터](simulink/results/)

MATLAB에서 `simulink` 폴더를 현재 폴더로 설정하고 `run_brake_project`를 실행하면 기본 비교 시험과 결과를 생성합니다. `verify_brake_project`는 시간 간격 수렴과 추가 제동 조건을 검산합니다. 저장된 결과는 초기 가정값에 대한 시뮬레이션 결과이며, 적용 범위와 제약은 모델 설명에 기록했습니다.

## 모델 공유

COMSOL 모델(`.mph`)을 올릴 때 사용한 COMSOL 버전과 변경한 해석 조건을 함께 기록합니다.
