"""12/04: 로봇 카메라가 잡히는지 확인 (1안 녹화 = 카드 밀기 장면을 로봇 카메라로 저장하기 전에).

  python3 cam_check.py         -> 3초 동안 사진을 받아 보고, 한 장을 logs/cam_check.jpg 로 저장
녹화 자체는 mission.py --station 이면 자동 (카드 앞 CENTER/CLOSE/PUSH 장면 -> ~/maze_home/vla_data/<시각>/).
"""
import os
import time

from common import load_config
from vision import Camera

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    cfg = load_config(None)
    cam = Camera(cfg["camera"])
    t0, n, last = time.time(), 0, None
    while time.time() - t0 < 3.0:
        f = cam.read()
        if f is not None and f is not last:
            n, last = n + 1, f
        time.sleep(0.03)
    if last is None:
        print(f"카메라 실패: 사진이 안 옴 ({cam.err or '프레임 없음'}). config.json 의 camera.source/index, USB 선 확인")
        return 1
    import cv2
    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    out = os.path.join(HERE, "logs", "cam_check.jpg")
    cv2.imwrite(out, last)
    free = os.statvfs(os.path.expanduser("~")).f_bavail * os.statvfs(os.path.expanduser("~")).f_frsize / 1e9
    print(f"카메라 OK: 3초에 {n}장, 크기 {last.shape[1]}x{last.shape[0]}, 저장 {out}")
    print(f"남은 저장 공간 {free:.1f} GB (한 판 녹화는 보통 수십 MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
