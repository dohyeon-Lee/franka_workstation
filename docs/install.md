# Franka DROID 설치와 설정 · 워크스테이션

## 1. 준비

기존 연구실 PC는 Ubuntu 24.04, Miniconda, Python 3.10, ROS 2 Humble, ZED SDK 5.1.2, pyzed 5.1을 사용합니다. 시스템 Python에는 PyYAML이 필요합니다. [주요 패키지 버전](../setup/versions.txt)은 설치된 환경의 일부를 기록한 참고 자료입니다. 새 PC에서 패키지와 ROS를 처음부터 설치하는 과정은 아직 검증하지 않았습니다.

워크스테이션 환경의 경로 아래에 bin/python과 opt/ros/humble/setup.bash가 있어야 합니다. Tk, Pillow, OpenCV ArUco, LeRobot, PyAV, ROS 메시지 모듈이 필요합니다. GELLO PC에는 별도로 ROS 2 Humble과 gello_driver를 설치하고 원격 대화형 Bash에서 init 명령으로 해당 환경이 준비되는지 확인합니다. 제어용 NUC는 franka_nuc의 설치 문서를 따릅니다.

## 2. 네트워크와 계정

현재 연구실에서는 기가비트 스위치에 네 장비를 연결합니다. 아래 값은 기존 설치 예시입니다. 실제 C2 IP는 Franka Desk의 Settings → Network에서 확인합니다.

| 장비 | 예시 주소 |
|---|---|
| 워크스테이션 | 192.168.0.101/24 및 172.16.0.1/24 |
| Franka 제어기 C2 | 192.168.0.102 |
| NUC | 192.168.0.103 |
| GELLO PC | 172.16.0.3 |

두 원격 계정에 워크스테이션의 SSH 공개키를 등록합니다. 비밀번호와 개인키 파일은 이 저장소에 넣지 않습니다. 설치 프로그램은 IP 설정, SSH 서버, 사용자 홈 설정을 변경하지 않습니다.

## 3. 로컬 구성

저장소 루트에서 새로 복제한 경우에만 예시를 복사합니다.

```bash
cp -n config.example.yaml config.yaml
nano config.yaml
./install.sh
./install.sh --check
```

- robot_serial은 FR3 일련번호입니다. wrist_serial과 external_serial은 각 ZED의 일련번호를 문자열로 입력합니다.
- workstation_env는 기존 Conda 환경 경로이고 conda_root는 Miniconda 설치 경로입니다. ssh_identity에는 개인키의 경로만 적습니다.
- nuc_root는 NUC의 start_server.sh가 있는 디렉터리입니다. 기존 서버는 /home/droid/dohyeon, 새 경로 예시는 /home/droid/dohyeon/franka_nuc입니다.
- nuc_conda와 gello_workspace는 해당 원격 PC의 절대 경로입니다. 네트워크와 ROS 도메인은 다른 장비와 맞춥니다.
- install.sh는 로컬 설정만 생성합니다. 장비 설정을 바꾸면 다시 실행합니다. 생성된 .local/, parameters.py, GELLO 및 카메라 보정 YAML은 덮어씁니다. 보정 알고리즘 설정을 유지하려면 해당 config.yaml.in을 수정합니다.
- collect_data/config.yaml은 수동 관리합니다. 새 데이터셋 이름, 작업 지시문, 저장 위치를 확인합니다.

## 4. 검증

아래 명령은 장비를 열지 않습니다.

```bash
./cam_cali/run.sh check
./gello_cali/run.sh local-check
./collect_data/run.sh local-check
```

이후 직접 호스트 신원을 확인하고 연결 상태를 검사합니다.

```bash
ssh -F .local/ssh_config nuc hostname
ssh -F .local/ssh_config gello hostname
./check_setup.sh
```

실제 장비별 GELLO 보정은 별도입니다. 새 복제본은 보정 파일을 포함하지 않습니다. 기존 시스템과 같은 장비라면 보정 담당자가 일련번호, 마운트, 드라이버와 오프셋을 확인한 뒤 해당 장비의 검증된 결과만 사용합니다. GELLO 보정 경로는 datasets/calibration/gello_calibration.json입니다. 카메라 보정 경로는 droid/droid/calibration/calibration_info.json입니다. 카메라 외부 보정 없이 수집하는 경우 후자는 없어도 됩니다.

## NUC 공개키 등록

NUC에서 먼저 SSH 서버를 준비하고 콘솔에 출력되는 호스트 키 지문을 확인합니다. 워크스테이션에서 config.yaml의 nuc_ip, nuc_user, ssh_identity를 확인하고 아래 명령을 실행합니다.

```bash
./install.sh
./install.sh --ssh-nuc
```

지정한 키 쌍이 없으면 OpenSSH가 새 Ed25519 키를 만들고 암호 문구를 묻습니다. 기존 키를 덮어쓰지 않습니다. 처음 접속할 때 NUC에서 확인한 호스트 지문과 일치하는 경우에만 진행합니다. 계정 암호 입력은 터미널에서 직접 합니다. 공개키만 등록하고 BatchMode로 NUC의 호스트 이름을 확인합니다. 암호 문구를 썼다면 로그인 세션의 ssh-agent에 해당 키를 등록해야 자동 접속할 수 있습니다. GELLO는 별도 등록 대상입니다.
