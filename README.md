# Franka Workstation

GELLO와 두 대의 ZED 카메라를 이용한 FR3 데모 수집용 저장소입니다. 제어 서버는 별도 저장소인 franka_nuc에서 관리합니다.

1. [설치와 설정](docs/install.md)에서 장비별 설정과 검사 절차를 확인합니다.
2. [설치 후 사용법](docs/use.md)에서 수집 시작, 저장, 종료 방법을 확인합니다.

| 위치 | 역할 |
|---|---|
| config.example.yaml | 장비 설정 양식 |
| setup/ | 로컬 설정 생성 및 참고 버전 |
| gello_cali/ | GELLO 보정과 정렬 확인 |
| cam_cali/ | ChArUco 보정과 평가 |
| collect_data/ | 세션 실행, UI, 영상 및 상태 저장 |
| droid/ | 이 워크플로에 사용하는 DROID 및 ROS 2 소스 |
| datasets/ | 장비별 보정 결과와 세션 데이터. Git 제외 |

기존 Robot_Franka의 수집 경로를 분리했습니다. 업로드, 변환, 정책 추론 도구는 원본에 있습니다. 새 장비와 실기 검증은 남아 있습니다.

NUC 공개키 등록은 [설치 문서](docs/install.md)의 `./install.sh --ssh-nuc` 절차를 따릅니다.
