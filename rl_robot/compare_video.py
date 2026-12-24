"""
compare_video.py - play.py로 찍은 영상들을 이름표를 붙여 나란히 합친다

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p compare_video.py out.mp4 "학습 전=a.mp4" "400회=b.mp4" "1,500회=c.mp4"
  ~/IsaacLab/isaaclab.sh -p compare_video.py --stack out.mp4 "학습 전=a.mp4" "학습 후=b.mp4"
--stack은 play.py --wide로 찍은 가로로 긴 영상을 위아래로 쌓는다.
"""

import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT      = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
CROP      = (slice(None), slice(180, 780))   # 로봇이 있는 가운데 부분만 (세로, 가로)
PANEL     = (400, 427)
BAR, GAP  = 44, 6
STACK_CROP  = (slice(140, 580), slice(60, 1280))
STACK_PANEL = (900, 325)


def label(text, width):
    img = Image.new("RGB", (width, BAR), (25, 25, 25))
    ImageDraw.Draw(img).text((width / 2, BAR / 2), text, font=ImageFont.truetype(FONT, 21),
                             fill="white", anchor="mm")
    return np.array(img)


def main(out, items, stack=False):
    crop, (w, h) = (STACK_CROP, STACK_PANEL) if stack else (CROP, PANEL)
    # 다음 칸까지의 간격 (가로, 세로)
    dx, dy = (0, h + BAR + GAP) if stack else (w + GAP, 0)
    names, paths = zip(*(i.rsplit("=", 1) for i in items))
    caps   = [cv2.VideoCapture(p) for p in paths]
    labels = [label(n, w) for n in names]
    size   = (w + dx * (len(caps) - 1), h + BAR + dy * (len(caps) - 1))
    writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), caps[0].get(cv2.CAP_PROP_FPS), size)
    while True:
        reads = [c.read() for c in caps]
        if not all(ok for ok, _ in reads):
            break
        canvas = np.full((size[1], size[0], 3), 255, np.uint8)
        for i, (_, frame) in enumerate(reads):
            x, y = i * dx, i * dy
            canvas[y:y + BAR, x:x + w] = labels[i]
            canvas[y + BAR:y + BAR + h, x:x + w] = cv2.resize(frame[crop], (w, h), interpolation=cv2.INTER_AREA)
        writer.write(canvas)
    writer.release()


if __name__ == "__main__":
    argv = [a for a in sys.argv[1:] if a != "--stack"]
    main(argv[0], argv[1:], stack="--stack" in sys.argv)
