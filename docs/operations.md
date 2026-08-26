# 시뮬레이터 및 실차 운영 지침

## 네이티브 워크스페이스 준비

이 저장소를 ROS 워크스페이스의 `src` 디렉터리 아래에 클론하고, 선언된 의존성을
설치한 뒤 `colcon build --symlink-install`로 빌드합니다. 주최 측에서 제공한 센서 및
차량 드라이버는 수정하지 않습니다.

대회 환경은 `/home/physicar/physicar_ws/run.sh`를 source하여 팀 코드를 실행합니다.
그 위치에는 저장소 `run.sh`를 찾아 실행하기만 하는 shim을 설치합니다. 워크스페이스
루트에 파이프라인 로직 사본을 두면 저장소만 갱신됐을 때 낡은 사본이 조용히 실패합니다.

```bash
# 차량/Codespace를 새로 세팅한 뒤 한 번만 실행한다.
/home/physicar/physicar_ws/2026-AMET/scripts/install_ws_entrypoint.sh
```

설치되는 진입점은 두 개이고, shim은 자기 이름을 보고 저장소의 같은 이름 스크립트로
위임합니다.

| 명령 | 용도 | 출발 조건 |
| --- | --- | --- |
| `source /home/physicar/physicar_ws/run.sh` | 대회 본선 | 신호등 초록 확인 후 출발 |
| `/home/physicar/physicar_ws/run_1.sh` | 연습·거동 시험 | 신호등 없이 즉시 출발 |

대회 공식 명령은 인자도 환경 변수도 필요 없습니다. vehicle 프로파일, 실주행,
초록불 대기가 기본값입니다.

```bash
source /home/physicar/physicar_ws/run.sh
```

신호등이 없거나 안 들어오는 자리에서 거동만 볼 때는 `run_1.sh`를 씁니다. 같은
파이프라인에서 신호등 인지 노드를 띄우지 않고(`AMET_START_DETECTOR=false`) 출발
게이트를 처음부터 열어둘 뿐(`AMET_START_TIMEOUT_SEC=0.0`), 센서 stale 정지와 장애물
감속·회피 같은 안전 로직은 그대로입니다. 게이트가 열려 있으므로 차선과 odometry가
유효해지는 즉시 차가 움직입니다. 실차에서는 바퀴를 띄우거나 비상정지를 잡을 수 있는
상태에서 실행합니다. 정지 상태로 인지·경로만 보려면 모터를 끕니다.

```bash
./run_1.sh                                # 신호등 없이 즉시 출발
AMET_ENABLE_MOTION=false ./run_1.sh       # 움직이지 않고 인지·경로만 확인
```

로그의 `start_gate=` 로 어느 쪽인지 확인할 수 있습니다. `GREEN ONLY` 면 `run.sh`,
`IMMEDIATE` 면 `run_1.sh` 입니다.

shim은 저장소를 `~/physicar_ws/2026-AMET` 또는 `~/physicar_ws/src/2026-AMET`에서
찾습니다. 다른 경로에 클론했다면 `AMET_REPO_DIR`로 지정합니다. source 되어도
운영진 셸을 종료시키지 않고, 결과 코드는 `AMET_LAST_STATUS`에 남습니다.

개발·모의주행용 override는 다음 환경 변수로 선택합니다.

```bash
AMET_PROFILE=sim AMET_ENABLE_MOTION=false \
  source /home/physicar/physicar_ws/run.sh
```

토픽 매핑, 제어 명령 제한, 입력 데이터 만료 시 정지 동작, 실차 비상 정지 절차를
모두 확인한 뒤에만 `AMET_ENABLE_MOTION=true`로 설정합니다.

## 현장 공식 운영 제약

2026-08 공지와 공식 Q&A에서 확인된 실차 운영 기준입니다.

- 차량 초기 설정에는 별도 모니터·키보드·마우스가 필요하지 않습니다. 노트북
  웹브라우저에서 원격 VS Code 화면으로 작업합니다.
- 실차 카메라는 simulator와 동일하게 드라이버에서 **15 fps로 고정**됩니다. 카메라
  하드웨어가 지원하더라도 대회 규정상 드라이버를 수정해 프레임률을 올릴 수 없습니다.
- COEX 실습 트랙장에서는 해당 팀의 배정 시간에만 차량을 부팅합니다. 배정 시간 밖에는
  복도 등 트랙장 외부 공간에서만 부팅할 수 있습니다.
- 여러 차량이 같은 공간에서 카메라·LiDAR를 동시에 streaming하면 무선 간섭이 생겨 다른
  팀의 연습을 방해할 수 있으므로, 트랙장 밖 부팅도 현재 연습 팀과 충분히 떨어진 곳에서
  합니다.
- COEX의 팀별 연습은 실제 대회 트랙에서 진행되어 **펜스가 있고**, 20:00~07:00
  스페이스쉐어 삼성센터 연습 트랙에는 **펜스가 없습니다**. 두 환경을 별도 scenario로
  검증합니다.

Simulator 접속이 끊기면 다음 순서로 복구합니다.

1. `app.physicar` 창을 닫고 다시 엽니다.
2. 브라우저 새로고침 후, 해결되지 않으면 모든 브라우저 창을 닫고 재접속합니다.
3. 로그아웃/로그인, 시크릿 모드, 다른 브라우저 순으로 시도합니다.
4. 마지막으로 더 안정적인 인터넷 환경에서 재시도합니다.

Chrome 전체 재시작은 주소창에서 `chrome://restart`를 사용할 수 있습니다.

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

## Codespace 자원 경쟁 — 화면 끊김의 원인과 팀 운영 규칙

주최 측 Codespace는 팀 전체가 하나의 컨테이너를 공유합니다. **4 vCPU(aarch64
Neoverse-V1)와 약 10 Mbps egress 상한**이 전부이므로, 여러 명이 동시에 Studio 화면을
열어두면 화면 끊김과 추론 지연이 동시에 발생합니다.

### 줄일 수 없는 고정 부하

| 프로세스 | CPU |
| --- | --- |
| `gz sim` (시뮬레이터 서버) | 1.11 코어 |
| `detector_node` (검증 중일 때) | 0.90 코어 |
| `webserver_node` (FastAPI) | 0.25 코어 |
| 합계 | **2.26 / 4 코어** |

여유는 약 1.7 코어뿐입니다.

### 접속 1개당 추가 비용 (2026-08-23 실측)

| 항목 | 대역폭 | CPU |
| --- | --- | --- |
| 3D 뷰어 (`/sim/ws`) | 0.33 Mbps | `gz-launch` 약 0.42 코어/뷰어 |
| VNC (`/vnc/websockify`) | 0.85 Mbps | `x11vnc` 공유 |
| `app.physicar` 탭 1개 합계 | 약 1.2 Mbps | 약 0.42 코어 |

카메라·라이다·states SSE 스트림은 여기에 추가됩니다. 여유 1.7 코어를 0.42로 나누면
**동시 3D 뷰어 4개가 물리적 한계**입니다.

### 끊김이 일어나는 방식

`/app` 페이지의 `RobotWatcher`는 `/health`를 4초 타임아웃으로 폴링하고, 연속 2회
실패하면 "Connection lost" 오버레이를 띄웁니다. CPU가 포화되면 uvicorn 응답이 4초를
넘겨 이 조건에 걸립니다. nginx는 `listen 80 sndbuf=524288`로 커널 송신 버퍼를 의도적으로
좁혀 두었으므로, 대역폭이 차면 오래된 프레임을 쌓지 않고 스트림이 먼저 멈춥니다.

동시 접속은 추론 지연도 직접 밀어올립니다. `infer_ms`는 뷰어가 늘어나면서
352 ms(런북 §6.3 실측)에서 **481 ms**까지 올라갔고, 그 결과 카메라 12.0 Hz 입력 대비
처리는 2.7 Hz에 머물렀습니다. 즉 **약 78%의 프레임이 처리되지 않습니다.** 이때도
`dropped`은 0으로 나오므로 §6.3의 경고대로 이 지표로 판단하면 안 됩니다.

### 팀 운영 규칙

1. `app.physicar` 탭은 쓸 때만 열고 끝나면 닫습니다. 확장이 활성화마다 이 탭을 자동으로
   열기 때문에 창을 새로 열 때마다 닫아야 합니다. 다른 탭으로 가려두면 대개 스트림이
   정지(park)하지만, 정지되지 않은 채 계속 흐르는 사례를 실측했으므로 닫는 것이 확실합니다.
2. VNC 카드는 필요한 사람만 펼칩니다. 단일 항목 중 대역폭이 가장 큽니다. `rqt_image_view`
   같은 GUI 도구는 컨테이너의 `DISPLAY=:1`에 그려지므로 이 경로가 필요합니다.
3. 코드만 볼 사람은 code-server만 사용합니다. 접속 주소는 사이트 루트이며(`/code`는 루트로
   302 리다이렉트), 자동으로 열린 `app.physicar` 탭만 닫으면 됩니다.
4. `colcon build`를 동시에 실행하지 않습니다. 4코어를 순간 포화시켜 끊김의 직접 원인이
   됩니다. `--parallel-workers 2`로 제한하거나 한 명씩 실행합니다.
5. 검증하지 않을 때는 detector launch를 종료합니다. 0.90 코어가 돌아옵니다.
6. 주행 측정처럼 정확도가 걸린 작업은 한 명이 독점합니다. 프레임이 밀리면 인지 노드의
   입력 자체가 흔들려 측정값을 신뢰할 수 없습니다.

### 점검 명령

```bash
nproc; cat /proc/loadavg
ps -eo pcpu,args --sort=-pcpu | head -8

# 접속별 대역폭 — bytes_sent 를 10초 간격으로 두 번 비교합니다
sudo ss -tnie 'sport = :9002'   # 3D 뷰어
sudo ss -tnie 'sport = :6080'   # VNC

# 컨테이너 전체 egress
cat /sys/class/net/eth0/statistics/tx_bytes

# 어느 클라이언트가 무엇을 요청하는지 — User-Agent 로 구분합니다
sudo tail -f /var/log/nginx/access.log
```

`nginx` 액세스 로그는 웹소켓과 SSE를 **연결이 닫힐 때만** 기록합니다. 특정 시각에
스트림 엔드포인트가 한꺼번에 찍혀 있으면 그것은 접속이 아니라 종료 기록입니다.

### ROS 도메인 주의

시뮬레이터와 팀 노드는 모두 `ROS_DOMAIN_ID` 미설정(도메인 0)에서 동작합니다. 셸에
`ROS_DOMAIN_ID=42` 같은 값이 남아 있으면 토픽이 하나도 보이지 않습니다. 또한
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`이고 CycloneDDS가 `lo` 인터페이스만 사용하므로,
팀원 개인 PC의 `rviz2`나 `ros2` 명령으로 이 시뮬레이터에 접속하는 것은 불가능합니다.
GUI 도구는 컨테이너 안에서 실행하고 VNC로 확인해야 합니다.

### app.physicar 파일 주의

`app.physicar`는 시뮬레이터와 무관한 URL 북마크 파일입니다. 비어 있는 것이 정상 상태이며,
이때 확장이 접속한 도메인의 `/app`으로 폴백합니다. 부팅 스크립트가 이 파일을 관리하므로
내용을 직접 채우거나 되살리지 않습니다.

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
