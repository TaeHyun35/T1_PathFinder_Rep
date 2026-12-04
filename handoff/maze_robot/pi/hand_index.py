"""12/04 1안: 누를 때 펴는 검지 각도 찾기 (나머지 손가락은 주먹). 바퀴 안 움직임.
  ~/handenv/bin/python hand_index.py 130,140,150      각도를 차례로 2.5초씩 보여 줌
  ~/handenv/bin/python hand_index.py 160 --save        이 각도를 config hand.push_index 로 저장
끝나면 손을 폄 (close).
"""
import sys
import time

from ble_hand import MicrobitBleHand
from common import load_config, save_config_patch

cfg = load_config()["hand"]
angles = [int(x) for x in sys.argv[1].split(",")]
h = MicrobitBleHand(cfg)
try:
    for a in angles:
        pose = list(cfg.get("curl", [130, 20, 20, 20, 20]))
        pose[1] = max(0, min(180, a))
        print(f"검지 {pose[1]}도 (나머지 주먹):", h.send(pose), flush=True)
        time.sleep(2.5)
    if "--save" in sys.argv:
        save_config_patch({"hand": {"push_index": angles[-1]}})
        print(f"저장: hand.push_index = {angles[-1]}")
finally:
    h.close()
