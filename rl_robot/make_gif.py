"""
make_gif.py - 비교 영상을 README에 넣을 GIF로 바꾼다 (0.5배속)

렌더링할 때마다 배경 픽셀이 조금씩 흔들려 GIF 용량이 커진다.
거의 변하지 않은 픽셀은 이전 프레임 값을 그대로 써서 용량을 줄인다.

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p make_gif.py in.mp4 out.gif
"""

import subprocess
import sys

import cv2
import numpy as np

THRESHOLD = 6       # 이보다 많이 변한 픽셀만 새로 그린다 (0~255). 크게 하면 잔상이 남는다
FILTER = ("setpts=2*PTS,fps=12.5,split[a][b];[a]palettegen=max_colors=128[p];"
          "[b][p]paletteuse=dither=none:diff_mode=rectangle")


def main(src, out):
    cap = cv2.VideoCapture(src)
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{w}x{h}",
         "-r", str(cap.get(cv2.CAP_PROP_FPS)), "-i", "-", "-vf", FILTER, out], stdin=subprocess.PIPE)
    shown = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if shown is None:
            shown = frame.copy()
        changed = cv2.blur(cv2.absdiff(frame, shown).max(axis=2), (3, 3)) > THRESHOLD
        changed = cv2.dilate(changed.astype(np.uint8), np.ones((5, 5))) > 0
        shown[changed] = frame[changed]
        ffmpeg.stdin.write(shown.tobytes())
    ffmpeg.stdin.close()
    if ffmpeg.wait():
        sys.exit("ffmpeg 변환 실패")


if __name__ == "__main__":
    main(*sys.argv[1:3])
