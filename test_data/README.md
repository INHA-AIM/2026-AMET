# Test data

Only small, redistributable fixtures belong in this directory. Recordings and
competition datasets must live in the team artifact store and be referenced by a
manifest with a checksum.

## 여기가 아니라 `data/` 에 넣어야 하는 것

이 폴더는 **Git 에 커밋되는 작은 테스트 fixture** 전용이다 — 단위·회귀 테스트가 읽는
프레임 몇 장, 잘라낸 bag 조각 수준. 수집한 세션·학습 데이터셋은 용량이 커서 커밋하지
않으므로 [`../data/`](../data/README.md) 에 두고 `datasets/manifest.yaml` 에 목록만 남긴다.

| 폴더 | 역할 | Git |
|---|---|---|
| `data/` | 데이터 실체 (bag, 이미지, 라벨) | 제외 |
| `datasets/` | 데이터 목록(장부) | 추적 |
| `test_data/` (여기) | 테스트 fixture | 추적 |
