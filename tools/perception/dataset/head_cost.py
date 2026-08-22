"""C1/C2/C3 후보 구성의 연산량과 마스크 해상도를 실측한다.

    python3 tools/perception/dataset/head_cost.py

왜 필요한가
-----------
"모델을 하나로 합치면 싸다"는 직관은 여기서 성립하지 않는다. seg 의 mask 분기 비용이
sem 모델을 통째로 돌리는 비용과 거의 같기 때문이다. 후보를 고를 때 추정하지 말고 이걸 돌린다.

주의: 여기 숫자는 **학습 그래프 기준**이다. 실제 배포는 NCNN + fuse 를 거치므로 조금 낮게
나온다(실측: 학습한 detect nc=2 가 1.334, 여기 yaml 빌드는 1.451). 구성 간 **비교**에는
문제없지만 Pi 예산 계산에는 export 한 모델의 값을 쓴다.

배경과 이 측정이 뒤집은 가정은 docs/03-perception/experiment-plan.md §0.
"""

import contextlib
import io
import warnings

warnings.filterwarnings("ignore")

import torch
import ultralytics.nn.tasks as T
from ultralytics.utils.torch_utils import get_flops, get_num_params

IMGSZ = 320

#: (표시명, 모델 클래스, yaml, nc). ``-sem`` 은 배포판에 따라 전용 클래스가 없을 수 있다.
BUILDS = [
    ("Detect nc=2 (cone, light)", T.DetectionModel, "yolo26n.yaml", 2),
    ("Sem    nc=1 (road)",
     getattr(T, "SemanticModel", None) or T.SegmentationModel, "yolo26n-sem.yaml", 1),
    ("Seg    nc=3 (road+cone+light)", T.SegmentationModel, "yolo26n-seg.yaml", 3),
]


def build(klass, cfg, nc):
    """ultralytics 의 빌드 로그를 삼키고 모델만 돌려준다."""
    with contextlib.redirect_stdout(io.StringIO()):
        return klass(cfg, nc=nc, verbose=False)


def describe(out):
    """중첩된 출력에서 텐서 shape 만 뽑는다."""
    if torch.is_tensor(out):
        return str(tuple(out.shape))
    if isinstance(out, (list, tuple)):
        return "[" + ", ".join(describe(o) for o in out) + "]"
    return type(out).__name__


def main():
    print(f"imgsz {IMGSZ}\n")
    print(f"{'구성':34s} {'params':>10s} {'GFLOPs':>9s}")
    flops = {}
    models = {}
    for name, klass, cfg, nc in BUILDS:
        m = build(klass, cfg, nc)
        models[name] = m
        flops[name] = get_flops(m, imgsz=IMGSZ)
        print(f"{name:34s} {get_num_params(m):10,d} {flops[name]:9.3f}")

    det, sem, seg = (flops[b[0]] for b in BUILDS)
    print(f"\n{'구성 합계':34s} {'GFLOPs/frame':>9s}")
    print(f"{'C2  detect 15Hz + sem 15Hz':34s} {det + sem:9.3f}")
    print(f"{'C2  detect 15Hz + sem  5Hz':34s} {det + sem / 3:9.3f}   <- road 를 낮춘 경우")
    print(f"{'C3  seg 단일':34s} {seg:9.3f}")
    print(f"\nseg 의 mask 분기 = {seg - det:.3f}, sem 모델 전체 = {sem:.3f} "
          f"→ 합쳐도 연산은 줄지 않는다.")

    # 경계 품질을 격자 해상도로 가늠한다. seg 는 proto 를 계수와 곱해 쓰므로 rank-32 근사다.
    print("\n마스크 출력 해상도")
    for name in list(models)[1:]:
        with torch.no_grad():
            out = models[name].eval()(torch.zeros(1, 3, IMGSZ, IMGSZ))
        print(f"  {name:32s} {describe(out)}")


if __name__ == "__main__":
    main()
