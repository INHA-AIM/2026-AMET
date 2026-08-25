# amet_won

NCNN 도로 segmentation 모델을 C++에서 직접 실행하고 결과를 차량 기준 BEV로
변환하는 ROS 2 패키지다. Python 추론 노드는 함께 실행하지 않는다.
모델 추론에는 원본 480×360 영상 전체를 사용한다. 추론이 끝난 출력 마스크에서
`y=0~120`을 제거하고 `y=121~359` 영역만 가로행 추출과 BEV 생성에 사용한다.

## 출력

- `/amet/perception/drivable_bev` (`nav_msgs/msg/OccupancyGrid`)
- `/amet/perception/road_left_boundary` (`nav_msgs/msg/Path`)
- `/amet/perception/road_right_boundary` (`nav_msgs/msg/Path`)

시각화는 원본 컬러 BEV 위에 다음 정보를 한 창으로 표시한다.

- 초록색: 주행 가능 영역
- 빨간색: 모델 출력에서 먼저 추출한 가로행의 좌우 폭
- 하늘색/자홍색: 가로행 양 끝을 각각 IPM한 좌우 경계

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
