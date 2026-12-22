# AMET 시뮬 자료

대회 시뮬 서비스는 종료됐습니다. 이 폴더는 저장된 정답 데이터 파서와 테스트를 보관합니다.
실차 실행 패키지에서는 정답을 요청하거나 발행하지 않습니다.

| 자료 | 위치 |
|---|---|
| 시뮬 카메라 명령과 당시 설정 | [config/sim](../../../config/sim) |
| 트랙 형상과 정답 경로 | [config/world](../../../config/world) |
| bag 분석과 자동 라벨 | [dataset](../dataset), [validate_sim.py](../validate_sim.py) |
| 주최 측 시뮬용 코드 | 태그 `archive/amet-2026/main` |
| 실차 최종 참고본 | 태그 `archive/amet-2026/race-seunghyun` |
| 통합 전후 비교 기준 | 커밋 `e9abfe2`의 run.sh, sim_truth_publisher.py, opencv/bev.py, record_session.sh, verify_s2.sh |

저장소 루트에서 `python3 -m unittest discover -s tools/perception/sim`으로 파서를 검증합니다.
과거 코드는 `git show e9abfe2:src/amet_perception/amet_perception/sim_truth_publisher.py`처럼 조회하세요.
