# amet_won

NCNN 도로 segmentation 모델을 C++에서 직접 실행하고 결과를 차량 기준 BEV로
변환하는 ROS 2 패키지다. Python 추론 노드는 함께 실행하지 않는다.
모델 추론에는 원본 480×360 영상 전체를 사용한다. 추론이 끝난 출력 마스크에서
`y=0~120`을 제거한 뒤 차량과 연결된 도로만 BEV로 변환한다.

BEV 마스크의 가장 큰 외곽 contour에서 image moment 중심을 계산한다. 결과는
다점 경로나 좌·우 직선이 아니라 차량 기준 미터 좌표 한 점이다. 오목한 영역의
모멘트 중심이 contour 밖에 생기면 가장 가까운 내부 픽셀로 이동시켜 중심점이
항상 주행 가능 영역 안에 있도록 한다. RANSAC, 경계선 피팅, 0.7 m 평행 이동,
직선 복도 절단은 사용하지 않는다.

## 출력

- `/amet/perception/drivable_bev` (`nav_msgs/msg/OccupancyGrid`)

시각화는 원본 컬러 BEV 위에 다음 정보를 한 창으로 표시한다.

- 초록색: 주행 가능 영역
- 노란 점: 각도와 길이 후처리가 적용된 최종 목표점
- 빨간 선: BEV 하단 중앙에서 후처리된 목표점까지 연결한 단일 직선. 차량
  정면 기준 절대 각도가 17도보다 크면 기본적으로 각도와 길이를 각각 1.3배로
  확대하며, BEV 범위를 벗어날 때는 방향을 유지한 채 경계에서 자른다.

중심점은 현재 시각화와 내부 결과에만 사용하며 ROS 토픽에는 전체 주행 가능 영역
`OccupancyGrid`만 발행한다.

## Ubuntu 20.04/ROS 1 호스트에서 rosbag 검증

호스트의 ROS 1 환경에서는 노드를 직접 실행하지 않는다. X11과 bag 디렉터리가
마운트된 ROS 2 Jazzy 컨테이너 `amet-bag-test-all` 안에서 빌드, 노드, bag을 모두
실행한다.

호스트 터미널 1에서 C++ 노드와 GUI를 실행한다.

```bash
docker exec -it amet-bag-test-all bash

cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amet_won
source install/setup.bash

ros2 run amet_won road_bev_node --ros-args \
  -p model_path:=/workspace/models/road_segmentation/v4_real_mix/best_ncnn_model \
  -p visualization:=true
```

호스트 터미널 2에서 같은 컨테이너에 들어가 bag을 재생한다.

```bash
docker exec -it amet-bag-test-all bash

source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash

ros2 bag play \
  "/bags/sessions/20260825_113518_practice1/bag" \
  --topics /camera/image_raw/compressed \
  --loop
```

bag 터미널에서 Space를 누르면 일시정지/재개된다. `--disable-keyboard-controls`를
추가하면 Space 제어가 작동하지 않는다. 시각화 없이 실제 주행용으로 실행할 때는
`visualization:=false`를 사용한다. 카메라 입력 토픽은 기본적으로
`/camera/image_raw/compressed`이다.
