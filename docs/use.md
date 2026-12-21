# 설치 후 사용법 · 데모 수집

장비별 설치와 검증을 끝낸 뒤 사용합니다. 기존 Robot_Franka와 이 복제본은 별도 세션과 잠금 파일을 사용하므로 동시에 실행하지 않습니다.

## 1. 시작 전

현장 담당자와 비상정지 장치, 실제 장착물의 하중 설정, HOME 및 작업 경로를 확인합니다. NUC 담당자가 해당 저장소의 사용법에 따라 서버를 한 번 시작하고 터미널을 유지합니다. 워크스테이션에서는 아래처럼 검사합니다.

```bash
cd ~/dohyeon/franka_workstation
./check_setup.sh
./check_posture.sh
```

GELLO 보정 결과가 없거나 장비가 달라졌다면 수집 전에 별도로 보정합니다. gello_cali/run.sh와 dry-run 모두 HOME 이동이 가능합니다. 카메라 보정은 cam_cali/run.sh check로 설정만 확인할 수 있습니다. 인자 없는 cam_cali/run.sh는 HOME 이동 및 보드 검출 후 자동 이동이 가능합니다.

## 2. 데이터셋 선택

collect_data/config.yaml의 collector에서 dataset_name, language_instruction, lerobot_repo_id와 dataset_root를 확인합니다. 기본 폴더는 datasets/test_demo입니다. 과제나 보정 모드를 변경할 때는 새 이름을 사용합니다.

| record_camera_extrinsics | 결과 |
|---|---|
| false · 기본 | 양쪽 RGB, 내부 파라미터, 시각, 관절, 그리퍼, Action 저장. 외부 행렬 생략, uncalibrated 표시, EEF 오버레이 꺼짐 |
| true | 두 카메라에 유효한 외부 보정이 필요합니다. 해당 장비의 보정값을 먼저 확인합니다. |

## 3. 녹화

아래 명령은 전용 환경을 불러오고 HOME 이동을 시작할 수 있습니다. 작업자가 현장에서 준비를 마친 뒤 직접 실행합니다.

```bash
./collect_data/run.sh
```

1. UI에서 두 카메라의 Live, Following OFF와 상태 메시지를 확인합니다. 빨간 오류가 있으면 녹화를 시작하지 않습니다.
2. GELLO를 Franka 관절 자세에 맞춥니다. 모든 관절의 정렬 표시를 확인합니다.
3. Record를 누르면 추종과 녹화가 시작됩니다.
4. Green은 성공, Fail 또는 녹화 중 Record 재입력은 실패로 저장합니다. 추종이 종료되고 HOME 복귀가 진행되므로 이동 범위를 비워 둡니다.
5. 현 설정은 마지막 3초를 잘라냅니다. 3초 이하의 에피소드는 저장되지 않습니다. Saved episodes가 증가하는지 확인합니다.

## 4. 종료와 저장 확인

녹화를 끝내고 HOME 복귀와 저장이 끝난 후 Save locally and exit를 누릅니다. 녹화 도중 Enter를 누르면 미저장 프레임이 폐기될 수 있습니다. 워크스테이션 종료 후 NUC 담당자가 별도로 서버 종료를 확인합니다.

- 성공 데이터는 datasets/과제명/success/lerobot에, 실패 데이터는 datasets/과제명/failure/lerobot에 있습니다.
- 각 폴더의 meta/info.json에서 수량을, meta/camera_calibration에서 에피소드별 보정 상태를 확인합니다.
- 오류가 발생하면 datasets/collection_sessions 아래 해당 세션의 ui.log, collector.log, teleop.log와 NUC 로그를 보존합니다. 미저장 pending_saves 파일은 삭제하지 않습니다.
