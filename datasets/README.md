# Dataset registry

Raw recordings, extracted images, labels, and generated datasets are not stored
in Git. `manifest.yaml` records reproducibility metadata and artifact identifiers
for datasets shared by the team.

Each immutable dataset version should record its source recording, collection
scenario, sensor topics, annotation schema, train/validation/test split, artifact
checksum, and creator. Never replace an existing artifact under the same dataset
ID; create a new version instead.

## data/ · datasets/ · test_data/ 의 차이

세 폴더가 비슷해 보이지만 역할이 다르다. **데이터 파일이 실제로 들어가는 곳은 `data/` 하나뿐**이다.

| 폴더 | 무엇이 들어가나 | Git |
|---|---|---|
| `data/` | 데이터 **실체** — bag, 이미지, 라벨, 압축 파일 | 제외 (README 만 추적) |
| `datasets/` (여기) | 데이터 **목록**. `manifest.yaml` 한 파일이 전부다 | **추적** |
| `test_data/` | 코드 테스트용 **작은 fixture** (프레임 몇 장 수준) | **추적** |

즉 `datasets/` 는 창고가 아니라 **장부**다. "어떤 데이터가 있고, 어느 커밋·조건으로 만들었고,
지금 어디 있는지"만 적는다. 실체는 `data/` 에 있고 규칙은 [`../data/README.md`](../data/README.md).
