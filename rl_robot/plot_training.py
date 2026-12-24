"""
plot_training.py - TensorBoard 학습 기록을 README용 그래프로 저장

실행 (rl_robot 폴더에서):
  ~/IsaacLab/isaaclab.sh -p plot_training.py logs/rsl_rl/franka_lift/<학습 폴더> ../img/rl_training.png
"""

import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

FONT         = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
LINE, INK, MUTED, GRID = "#257de0", "#191919", "#666666", "#e6e6e6"
PENALTY_STEP = 417     # 기본 예제가 10,000스텝(= 24스텝 x 417회)에서 움직임 벌점을 1,000배로 키운다
CHECKPOINT   = 400
PANELS = [
    ("Train/mean_reward",                      "평균 보상",                       1),
    ("Episode_Reward/lifting_object",          "큐브 들기 보상",                  1),
    ("Episode_Reward/object_goal_tracking",    "목표 위치로 옮기기 보상",         1),
    ("Episode_Termination/object_dropping",    "큐브를 떨어뜨려 끝난 비율 (%)", 100),
]


def main(log_dir, out):
    font_manager.fontManager.addfont(FONT)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    log = EventAccumulator(log_dir)
    log.Reload()

    fig, axes = plt.subplots(2, 2, figsize=(11, 6.4), dpi=120, sharex=True)
    for ax, (tag, title, scale) in zip(axes.flat, PANELS):
        x, y = zip(*[(e.step, e.value * scale) for e in log.Scalars(tag)])
        ax.plot(x, y, color=LINE, linewidth=2, solid_joinstyle="round", zorder=3)
        ax.axvline(PENALTY_STEP, color=MUTED, linewidth=1.5, dashes=(4, 2.7), zorder=2)
        i = x.index(CHECKPOINT)
        for px, py in ((x[i], y[i]), (x[-1], y[-1])):
            ax.plot(px, py, "o", color=LINE, markersize=9, markeredgecolor="white", markeredgewidth=2, zorder=4,
                    clip_on=False)
        ax.annotate(f"{y[-1]:.1f}", (x[-1], y[-1]), xytext=(9, 0), textcoords="offset points",
                    va="center", color=INK, fontsize=10, annotation_clip=False)
        ax.set_title(title, loc="left", color=INK, fontsize=12)
        ax.grid(axis="y", color=GRID, linewidth=1)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
        ax.tick_params(colors=MUTED, length=0, labelsize=9)
        ax.set_xlim(0, 1500)
        ax.set_xticks(range(0, 1501, 300))
        ax.set_xticklabels([f"{v:,}" for v in range(0, 1501, 300)])
    for ax in axes[1]:
        ax.set_xlabel("학습 반복 횟수", color=MUTED, fontsize=10)
    fig.text(0.01, 0.012, f"점선: {PENALTY_STEP}회, 움직임 벌점이 1,000배로 커지는 시점   |   "
                          f"점: 비교 영상에 쓴 {CHECKPOINT}회와 1,500회 모델", color=MUTED, fontsize=10)
    fig.tight_layout(rect=(0, 0.045, 0.985, 1), h_pad=2, w_pad=3)
    fig.savefig(out, facecolor="white")


if __name__ == "__main__":
    main(*sys.argv[1:3])
