# COMSOL 디스크·패드 열해석

| 노면 μ | System A — 유압식·룰 기반 ABS | System B — EMB·연속 슬립 PI ABS | 결과 |
| --- | --- | --- | --- |
| 0.9 | [09SystemA.mph](mu_09/09SystemA.mph) | [09SystemB.mph](mu_09/09SystemB.mph) | [온도 이력](results/mu_09/Test2_FL_Thermal_Comparison.png) |
| 0.2 | [02SystemA.mph](mu_02/02SystemA.mph) | [02SystemB.mph](mu_02/02SystemB.mph) | [온도 이력](results/mu_02/Test2_FL_Thermal_Comparison.png) |

COMSOL Multiphysics 6.4에서 파일을 열고 **Results → 3D temperature** 또는 **Interface temperature**를 선택한다. **Tables → Test2 thermal history**에는 온도와 에너지 수지가 들어 있다. 각 노면 폴더의 `A_FL_import.csv`와 `B_FL_import.csv`는 제출 모델에 내장된 입력과 같다. [1D 약형 검산 모델](WeakForm_1D_Check.mph) · [전체 A/B 결과표](results/Case_Summary.csv) · [COMSOL FEM Analysis](../docs/COMSOL_FEM_Analysis.md)

## 입력 재생성

이 폴더를 PowerShell의 현재 경로로 설정한 뒤 실행한다. Windows의 Python 실행기(`py`)와 NumPy가 필요하다. 입력만 재생성하면 `generated-inputs/mu_02`와 `generated-inputs/mu_09`에서 제출 CSV와 같은 파일을 확인할 수 있다.

```powershell
py prepare_inputs.py '../MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000' './generated-inputs' --pedal-time 1.0
```

## 열해석 재실행

Windows의 COMSOL 6.4(Heat Transfer Module, Application Libraries의 `brake_disc.mph`)와 Python의 NumPy·SciPy·Matplotlib가 필요하다. 설치 디렉터리가 기본 경로(`C:\Program Files\COMSOL\COMSOL64\Multiphysics`)와 다르면 `RunDiscThermal.ps1`의 실행 파일 경로와 `BuildDiscThermal.java`의 예제 모델 경로를 맞춘다.

```powershell
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File .\RunDiscThermal.ps1 -RunFolder '../MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000'
```

입력 CSV를 가공하고, `BuildDiscThermal.java`로 계산한 뒤 `plot_thermal.py`와 `ExportDiscPlots.java`로 결과를 출력한다. 생성한 MPH와 CSV는 입력 실행 폴더와 같은 위치의 `COMSOL_strong_brake_20261128_152000` 아래에 저장된다. 노면 파일명은 각각 `Test2_FL_A_Thermal.mph`와 `Test2_FL_B_Thermal.mph`다.
