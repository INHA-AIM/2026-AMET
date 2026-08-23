# Model artifacts

팀원이 clone 직후 추론 코드를 개발할 수 있도록 선택한 소형 모델 산출물은 Git에 함께
커밋한다. 전체 학습 실행(`runs/`), `last.pt`, 중간 checkpoint와 재생성 가능한 plot은
커밋하지 않는다.

## 구조

```text
models/
  manifest.yaml
  object_detection/
    <모델 버전>_<실험 이름>/
      weights/
        best.pt
      best_ncnn_model/          # NCNN 배포본이 있을 때만
        model.ncnn.bin
        model.ncnn.param
        metadata.yaml
  road_segmentation/
    v1_binary/
      weights/best.pt
      best_ncnn_model/
      evaluation.json
```

- 모델 버전과 실험은 상위 디렉터리로 구분하고, 각 학습 실행의 최상 checkpoint 이름은
  Ultralytics 관례인 `best.pt`로 유지한다.
- `v1`은 모델 산출물 세대다. 데이터셋이나 클래스 정의를 크게 바꾸면 `v2`로 올리고,
  증강·하이퍼파라미터 비교는 같은 버전의 실험 이름으로 구분한다.
- 현재 object detector의 클래스는 `cone`, `traffic_light`다. 신호등 색상은 검출 box 안에서
  HSV 후처리하므로 detector 클래스에 포함하지 않는다.
- NCNN 디렉터리 이름은 Ultralytics 형식 인식을 위해 반드시 `*_ncnn_model`로 끝낸다.
- 추가하거나 교체한 파일은 `manifest.yaml`에 경로와 SHA-256 checksum을 기록한다.
- road 모델은 `evaluate_road_sem.py`의 주행 gate와 PT/NCNN parity를 모두 통과한 경우에만
  `register_road_sem_model.py`로 등록한다. **현재 등록 모델이 없으면 CV road가 정본**이다.
