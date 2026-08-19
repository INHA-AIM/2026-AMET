# 인지팀 개발 및 데이터 워크플로

이 문서는 현재 인지팀의 작업 책임과 병렬 개발 규칙을 정리한다. 역할은
영구적인 코드 소유권이 아니며, 기법과 일정이 바뀌면 팀 합의로 조정한다.

## 현재 역할

| 담당 | 현재 책임 | 주요 산출물 |
|---|---|---|
| 장원정 | 시뮬레이터 데이터 수집 | 원본 ROS 메시지 기록, 수집 메타데이터, dataset ID |
| 장원태 | OpenCV 기반 차로 인지 | 차로, 중앙 노란 점선, 외곽 흰 경계선 검출 backend와 테스트 |
| 안승현 | 학습 기반 인지 조사와 데이터 가공 | 후보 논문·공식 구현 검증, 학습 형식 변환, 모델 학습·비교 기준 |

논문 및 공식 구현은 개인 연구 환경에서 조사한다. 팀이 재현하는 데 필요한
결론, 설정, 변환 코드와 실행 방법만 이 저장소에 독립적으로 정리한다.

## 디렉토리 규칙

인지 관련 구현은 다음 경계를 따른다. 폴더는 해당 작업의 첫 구현과 함께
추가하며, 비어 있는 디렉토리만 미리 만들지 않는다.

```text
src/amet_perception/amet_perception/
  perception_node.py            # 공통 ROS 입출력과 PerceptionState 변환
  backends/
    base.py                      # backend 공통 계약
    opencv/                      # OpenCV 차로·경계선 인지
    learned/<candidate>/         # 학습 모델별 runtime adapter
  postprocess/                   # 기법에 독립적인 후처리

tools/perception/
  data_collection/              # rosbag 기록과 수집 검증
  dataset/                      # 추출, 라벨 변환, split 생성과 검사
  training/<candidate>/         # 후보별 학습·export 진입점
  benchmark/                    # 공통 정확도·지연시간 평가

config/perception/              # backend별 파라미터
datasets/manifest.yaml          # 데이터 버전과 외부 artifact 메타데이터
models/manifest.yaml            # 모델 버전, 형식, checksum과 artifact 식별자
test_data/perception/           # 작고 재배포 가능한 회귀 테스트 fixture
```

`perception_node.py`는 센서 구독과 `/amet/perception/state` 발행을 담당하고,
OpenCV 및 학습 모델의 세부 출력은 backend 내부에 둔다. tensor, mask, 특정
프레임워크 타입을 `PerceptionState`에 추가하지 않는다.

`amet_msgs`, `perception_node.py`, 공통 launch, `package.xml`, 공통 profile은
인지팀 공유 지점이다. 수정 전 팀 채널에 알리고 한 사람이 통합한다.

## 데이터 수집과 버전 관리

수집 단계에서는 이미지로 재인코딩하거나 라벨 형식으로 변환하지 않고 센서
메시지를 rosbag으로 보존한다. 최소 수집 대상은 다음과 같다.

- `/camera/image_raw/compressed`
- `/scan` 및 `/scan_filtered`
- `/odom`과 `/imu`
- 사용 가능한 시뮬레이터 ground truth와 `/clock`

각 수집본에는 dataset ID, 날짜, 시나리오·맵, 환경 조건, 토픽과 QoS, 수집
시점의 Git commit을 기록한다. bag, 이미지, 라벨과 학습 산출물은 artifact
저장소에 보관하고 Git에는 manifest와 재현 코드만 커밋한다.

데이터 split은 연속 프레임을 무작위로 섞지 않고 주행 또는 시나리오 단위로
나눈다. 같은 구간의 인접 프레임이 train과 test에 동시에 들어가는 누수를
막기 위함이다.

## 공동 라벨링과 모델 선정 순서

1. 먼저 인지 대상의 우선순위와 클래스·annotation 규칙을 합의한다.
2. 소량의 대표 데이터를 세 명이 함께 pilot 라벨링한다.
3. pilot 결과를 학습·시각화하여 빠진 클래스와 애매한 경계 규칙을 수정한다.
4. annotation 규칙을 고정하고 Roboflow에서 전체 데이터를 분담해 라벨링한다.
5. dataset version과 시나리오 단위 train/validation/test split을 확정한다.
6. 우선순위에 따라 후보 모델을 담당자별로 나누어 동일 데이터로 학습한다.
7. OpenCV baseline과 학습 모델을 같은 test split 및 rosbag으로 평가한다.
8. 선택된 backend를 먼저 `sim` profile에 연결하고 검증 후 vehicle 적용을
   결정한다.

Roboflow project credential과 API key는 Git에 저장하지 않는다. export한 이미지,
라벨과 dataset archive도 artifact 저장소에서 관리하고 Git에는 dataset version과
변환 규칙만 기록한다.

전체 라벨링부터 시작하지 않는 이유는 annotation 규칙이 바뀌었을 때 대규모
재작업이 발생하기 때문이다. pilot 데이터가 실제 학습과 평가 코드까지 한 번
통과한 후 본 라벨링을 시작한다.

## 공통 비교 기준

- 차로, 중앙 노란 점선, 외곽 흰 경계선 등 대상별 정확도
- 프레임 간 출력 안정성과 누락·오검출 장면
- 동일 입력 해상도에서의 latency, FPS와 메모리 사용량
- 목표 실행 장치 및 ROS 2 runtime 이식 가능성
- ONNX 등 배포 형식으로의 export 가능 여부
- 필요한 라벨 수, 가공 비용과 유지보수 난이도

비교 결과에는 dataset version, model artifact version, Git commit, 실행 환경과
파라미터를 함께 기록한다. 정확도가 높더라도 목표 장치에서 요구 주기를
만족하지 못하는 모델은 최종 후보로 선택하지 않는다.

## Git 작업 규칙

- 데이터 수집·검사 도구처럼 독립적이고 기본 실행을 깨지 않는 작은 변경은
  `main`에 직접 반영한다.
- OpenCV와 후보 학습 모델은 서로 다른 접근을 실험하므로
  `exp/perception-opencv`, `exp/perception-<candidate>`와 같은 짧은 브랜치를
  사용한다.
- 개인별 장기 브랜치를 만들지 않으며, 공통 계약을 먼저 `main`에 반영한 뒤
  각 backend를 개발한다.
- 미완성 backend를 `main`에 합칠 때는 기본값에서 비활성화하고 mock, sim,
  vehicle의 기존 실행을 깨뜨리지 않아야 한다.
