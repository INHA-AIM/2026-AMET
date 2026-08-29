# road_real_mix_20260825_v1

`road_sim2real_v1/weights/last.pt`를 초기 가중치로 사용해 2026-08-25 실차와 road_binary_v3 시뮬 데이터를 혼합 fine-tuning한 결과다.

## 학습

- 40 epochs, AdamW, lr0 0.001, batch 32, seed 9
- batch 노출 기준 sim 60.002%, real 39.998%
- sim train 5,381장, real train 1,592장
- `20260825_171345` 세션 전체를 train에서 제외
- real validation은 해당 holdout 세션의 human-corrected 19장
- sim 5,381장 중 3,769장에 실제 실차 train 영상의 Lab 통계와 blur/noise/vignette/JPEG 열화를 적용
- best checkpoint: epoch 8

## 평가

- 독립 real holdout: mIoU 0.97109, pixel accuracy 0.99071
- sim holdout 1,714장:
  - 시작 모델 mIoU 0.9932768
  - 새 best 모델 mIoU 0.9925833
  - 절대 변화 -0.000694, catastrophic forgetting gate 통과

정확한 값은 `evaluation_summary.json`, 학습 곡선은 `results.csv`에 있다.

## 실차 bag 단독 추론 영상

`bag_inference_raw/`에 목표 카메라 자세인 15도 하향 bag 9개 영상을 저장했다. 총 10,791프레임이며 모든 MP4를 다시 열어 해상도와 frame count를 확인했다.

- 화면 왼쪽: 원본 카메라
- 화면 오른쪽: `weights/best.pt`의 직접 semantic mask overlay
- 사용하지 않은 것: ensemble, grey-world 입력, temporal propagation, optical flow, BEV gate, connected-component 후처리

영상별 프레임 수·길이·마스크 통계는 `bag_inference_raw/manifest.json`, 9개 세션의 중간 프레임 모음은 `bag_inference_raw/midpoint_review_sheet.jpg`에 있다.

## 주의

초기 실행 중 잘못된 출력 경로와 실차 mask class 값 문제를 1 epoch 완료 전에 발견해 중단했다. 해당 불완전 run은 `../road_real_mix_20260825_v1_failed_config/`로 격리했으며 최종 모델이나 영상 생성에는 사용하지 않았다.

자율주행 `race` 브랜치의 코드와 기존 ROS topic은 변경하지 않았다.
