"""
compare_video.py - play.py로 찍은 영상들을 이름표를 붙여 나란히 합친다

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p compare_video.py out.mp4 "학습 전=a.mp4" "400회=b.mp4" "1,500회=c.mp4"
"""

import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT      = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
CROP      = (slice(None), slice(180, 780))   # 로봇이 있는 가운데 부분만 (세로, 가로)
PANEL     = (400, 427)
BAR, GAP  = 44, 6


def label(text):
    img = Image.new("RGB", (PANEL[0], BAR), (25, 25, 25))
    ImageDraw.Draw(img).text((PANEL[0] / 2, BAR / 2), text, font=ImageFont.truetype(FONT, 21),
                             fill="white", anchor="mm")
    return np.array(img)


def main(out, items):
    names, paths = zip(*(i.rsplit("=", 1) for i in items))
    caps   = [cv2.VideoCapture(p) for p in paths]
    labels = [label(n) for n in names]
    size   = (PANEL[0] * len(caps) + GAP * (len(caps) - 1), PANEL[1] + BAR)
    writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), caps[0].get(cv2.CAP_PROP_FPS), size)
    while True:
        reads = [c.read() for c in caps]
        if not all(ok for ok, _ in reads):
            break
        canvas = np.full((size[1], size[0], 3), 255, np.uint8)
        for i, (_, frame) in enumerate(reads):
            x = i * (PANEL[0] + GAP)
            canvas[:BAR, x:x + PANEL[0]] = labels[i]
            canvas[BAR:, x:x + PANEL[0]] = cv2.resize(frame[CROP], PANEL, interpolation=cv2.INTER_AREA)
        writer.write(canvas)
    writer.release()


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:])
