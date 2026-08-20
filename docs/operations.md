# 시뮬레이터 및 실차 운영 지침

## 네이티브 워크스페이스 준비

이 저장소를 ROS 워크스페이스의 `src` 디렉터리 아래에 클론하고, 선언된 의존성을
설치한 뒤 `colcon build --symlink-install`로 빌드합니다. 주최 측에서 제공한 센서 및
차량 드라이버는 수정하지 않습니다.

대회 환경은 `/home/physicar/physicar_ws/run.sh`를 source하여 팀 코드를 실행합니다.
저장소의 진입 스크립트를 해당 위치에 배치하거나, 저장소의 스크립트를 호출하는 짧은
연결 스크립트를 둡니다. 실행 동작은 다음 환경 변수로 선택합니다.

```bash
AMET_PROFILE=sim AMET_ENABLE_MOTION=false \
  source /home/physicar/physicar_ws/run.sh
```

토픽 매핑, 제어 명령 제한, 입력 데이터 만료 시 정지 동작, 실차 비상 정지 절차를
모두 확인한 뒤에만 `AMET_ENABLE_MOTION=true`로 설정합니다.

## 주최 측 제공 Codespace 운영 원칙

대회 전까지 주최 측에서 제공한 Codespace는 시뮬레이터 검증뿐 아니라 빠른 반복 개발에도
사용할 수 있습니다. Codespace의 별도 작업 디렉터리에 팀 저장소를 클론하고 `pull`하여
최신 코드를 검증합니다. 주최 측에서 제공한 시뮬레이터, 센서 및 차량 드라이버 코드는
수정하지 않습니다.

시뮬레이터에서 확인하면서 발견한 작은 오류, 설정값 또는 토픽 연결 문제는 Codespace에서
직접 수정할 수 있습니다. 수정 전 `git status`와 현재 브랜치를 확인하고, 다른 팀원의
변경을 먼저 `pull --rebase`로 반영합니다. 수정 후에는 가능한 검사를 실행한 다음 작은
단위로 커밋하고 즉시 `main`에 push합니다.

```bash
git status
git pull --rebase origin main
./scripts/check.sh --quick
git add <변경한 파일>
git commit -m "<작고 명확한 변경>"
git push origin main
```

push가 거절되면 force-push하지 않고 다시 `pull --rebase`한 뒤 검사와 push를 반복합니다.
메시지·토픽·launch 계약 변경, 대규모 구조 변경, 장시간 미완성으로 남을 작업은
Codespace에서 즉흥적으로 `main`에 반영하지 않고 `exp/*` 또는 `refactor/*` 브랜치에서
검토합니다. 충돌 가능성이 높은 공통 파일을 수정할 때는 작업 전에 팀에 알립니다.

Codespace에는 커밋하지 않은 변경, 모델 원본, 학습 데이터 또는 비밀정보를 장기간
보관하지 않습니다. 검증 결과에는 커밋 SHA, 실행 프로필, 모델 버전 및 시나리오를
기록합니다. 개발 장소와 관계없이 원격 저장소의 `main`이 팀이 공유하는 유일한 개발
기준입니다.

## 시뮬레이터 검증

시뮬레이터 검증을 마치면 검증에 사용한 정확한 커밋에 태그를 지정합니다.

```bash
git tag -a sim-ok/YYYYMMDD-N -m "profile, model version, scenario, result"
git push origin sim-ok/YYYYMMDD-N
```

실차 통합을 시작할 때만 최신 `sim-ok/*` 태그에서 `race` 브랜치를 생성합니다. 현장에서는
지정된 통합 담당자 한 명이 변경 사항을 관리하고, 모든 실차 수정 사항을 `main`에도
반영합니다. 최종 제출 커밋에는 변경되지 않는 `competition-final` 태그를 지정합니다.

## 저장소 설정

`main`에는 팀원의 직접 push를 허용하되 브랜치 삭제와 force-push를 차단하고 linear
history를 유지하도록 설정합니다. Pull Request는 필수로 강제하지 않습니다. CI는 push
후 빠르게 문제를 확인하는 장치이므로 `main`이 깨졌다면 다른 작업보다 수정 또는
revert를 우선합니다.
