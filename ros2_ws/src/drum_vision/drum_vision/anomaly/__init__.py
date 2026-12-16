"""이상 탐지 모델 (정상 드럼만으로 기준을 만들고 새 장면에 점수를 매김): AnomalyDINO · SubspaceAD · CFM.

torch · timm · torchvision · scipy · OpenCV 가 있는 환경(반입 검사 서버의 모델용 venv, 검사 서버 도커 이미지)에서만 import 합니다.
가중치 폴더는 set_weights_dir() 또는 환경 변수 DRUM_VISION_WEIGHTS 로 줍니다 (backbone.py).

    from drum_vision import anomaly
    anomaly.set_weights_dir(".../models/weights")
    model = anomaly.AnomalyDINO("dinov2_vits14").fit(normal_images, masks)
    result = model.score(image, mask)      # Result(score, map, patches)

장면(카메라 + 드럼 위치)마다 모델 하나씩: anomaly.bank.ModelBank. 출처 · 라이선스는 각 파일 머리말과 licenses/, cfm/LICENSE.txt.
"""
from .anomalydino import AnomalyDINO
from .backbone import BACKBONES, WEIGHTS_ENV, Backbone, Result, set_weights_dir, weights_dir
from .cfm import CFM
from .subspacead import SubspaceAD

__all__ = ["AnomalyDINO", "SubspaceAD", "CFM", "Backbone", "BACKBONES", "Result", "WEIGHTS_ENV", "set_weights_dir",
           "weights_dir"]
