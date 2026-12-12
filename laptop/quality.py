"""
AI 품질 검사 (오프라인) — 녹화의 바퀴마다 "잘못 찍혔는지"를 규칙과 AI로 검사하고 비교 (노트북)

  python laptop/quality.py recordings/walk*.csv
  python laptop/quality.py recordings/walk05.csv --out recordings/results

2단계 설계서(docs/STAGE2_REALTIME_AI.md) 6장 1번: 실시간으로 붙이기 전에, 지금까지 녹화로 먼저 해 본다.

결과 (녹화 이름 기준, 기본은 녹화와 같은 폴더 / --out 폴더)
  walk10_features.csv  바퀴마다 특징 값 + 규칙 판정 + AI 점수·판정
  walk10_quality.png   시간에 따른 일치율·AI 점수, 규칙·AI가 표시한 바퀴, 지도 위 위치
  quality_summary.csv  녹화별로 규칙과 AI가 표시한 바퀴 수, 정답 라벨과 비교

바퀴마다 특징 (설계서 4.1)
  score       지도와 겹친 비율 (일치율)       낮으면 위치를 놓침
  n_points    유효한 점 개수                  적으면 가림, 선 끊김
  near_ratio  30cm 안 점 비율                 높으면 몸·손·물체가 가림
  speed       직전 바퀴 대비 이동 속도 (m/s)  너무 빠르면 위치가 튐
  turn_rate   회전 속도 (°/s)                 크면 회전 잔상
  retry       다시 시도해서 위치를 찾았는지   1이면 불안정

검사 방법
  규칙 (기준선) : score < 0.35 또는 speed > 1.2 또는 turn_rate > 60 이면 이상치
  AI            : IsolationForest(scikit-learn). 정상 녹화(walk10, walk17)의 바퀴들로 "평소 모습"을 배우고,
                  평소와 다른 바퀴에 높은 점수(0~1)를 줌. 학습 바퀴의 98%가 넘지 않는 점수를 기준선으로 씀.
                  학습에 쓴 녹화를 검사할 때는 그 녹화를 빼고 다시 학습 (자기 자신으로 시험하지 않게).
  scikit-learn이 없으면 규칙만으로 검사한다.

정답 라벨 (recordings/labels.csv): 사람이 지도·기록을 보고 "문제 구간"을 적은 파일
  recording,start_s,end_s,kind,source
  walk03,0,4.5,높이 바뀜,LOG 2026-12-10
"""
import argparse
import csv
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ.setdefault("MPLBACKEND", "Agg")
import slam2d  # noqa: E402

FEATURES = ["score", "n_points", "near_ratio", "speed", "turn_rate", "retry"]
RULE = {"score": 0.35, "speed": 1.2, "turn_rate": 60.0}
AI_QUANTILE = 98  # 학습 바퀴 중 이 비율(%)이 넘지 않는 점수를 기준선으로
COL_RULE, COL_AI, INK, INK2, GRID = "#f47230", "#257de0", "#191919", "#666666", "#e6e6e6"


# ---------------------------------------------------------------- 특징 만들기
def scan_features(path):
    """녹화 하나 → (특징 dict 목록, 위치 배열). slam2d의 기본 설정으로 위치를 계산한다."""
    a = slam2d.build_parser().parse_args([path, "--no-show"])
    scans = slam2d.load_walk(path)
    info = []
    poses, scores, times, _, _ = slam2d.run_slam(scans, a, info)
    rows = []
    for k, ((i, t), pose, sc) in enumerate(zip(times, poses, scores)):
        d = scans[i][2] / 1000.0
        valid = d > 0  # 0 = 측정 실패
        n_ok = int(((d >= a.min_range) & (d <= a.max_range)).sum())
        near = float((d[valid] < a.min_range).mean()) if valid.any() else 1.0
        if k == 0:
            speed = turn = 0.0
        else:
            dt = max(t - times[k - 1][1], 0.05)
            speed = float(np.hypot(*(pose[:2] - poses[k - 1][:2])) / dt)
            turn = float(abs(np.degrees(slam2d.wrap(pose[2] - poses[k - 1][2]))) / dt)
        rows.append({"scan": i, "t_s": round(float(t), 3), "x_m": round(float(pose[0]), 3),
                     "y_m": round(float(pose[1]), 3), "score": round(float(sc), 3), "n_points": n_ok,
                     "near_ratio": round(near, 3), "speed": round(speed, 3), "turn_rate": round(turn, 2),
                     "retry": int(info[k]["retry"])})
    return rows


def rule_flag(r):
    return int(r["score"] < RULE["score"] or r["speed"] > RULE["speed"] or r["turn_rate"] > RULE["turn_rate"])


def matrix(rows):
    return np.array([[r[f] for f in FEATURES] for r in rows], dtype=float)


# ---------------------------------------------------------------- AI
def train_ai(rows):
    """IsolationForest 학습. 반환: (모델, 기준 점수) 또는 None (scikit-learn 없음)"""
    try:
        from sklearn.ensemble import IsolationForest
    except ImportError:
        return None
    X = matrix(rows)
    model = IsolationForest(n_estimators=200, random_state=0).fit(X)
    s = -model.score_samples(X)  # 0~1, 클수록 평소와 다름 (보통 0.5 안팎)
    return model, float(np.percentile(s, AI_QUANTILE))


def ai_scores(model, rows):
    return -model.score_samples(matrix(rows))


# ---------------------------------------------------------------- 라벨
def load_labels(path):
    out = {}
    if not path or not os.path.exists(path):
        return out
    with open(path, encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            try:
                out.setdefault(r["recording"].strip(), []).append(
                    (float(r["start_s"]), float(r["end_s"]), r.get("kind", "").strip()))
            except (KeyError, ValueError):
                print(f"  ⚠ 라벨 줄을 읽을 수 없어 건너뜀: {r}")
    return out


def in_labels(t, spans):
    return any(lo <= t <= hi for lo, hi, _ in spans)


# ---------------------------------------------------------------- 그림
def plot(name, rows, spans, thr, png):
    import matplotlib.pyplot as plt
    t = np.array([r["t_s"] for r in rows])
    t = t - t[0]
    t0 = rows[0]["t_s"]
    sc = np.array([r["score"] for r in rows])
    rf = np.array([r["rule"] for r in rows], bool)
    has_ai = rows[0].get("ai_score") is not None
    ai = np.array([r["ai_score"] for r in rows]) if has_ai else None
    af = np.array([r["ai"] for r in rows], bool) if has_ai else np.zeros(len(rows), bool)
    xy = np.array([[r["x_m"], r["y_m"]] for r in rows])

    fig = plt.figure(figsize=(14, 7.5))
    gs = fig.add_gridspec(3, 2, width_ratios=[2.2, 1], height_ratios=[1, 1, 0.55], hspace=0.35, wspace=0.18)
    axs = [fig.add_subplot(gs[0, 0])]
    axs += [fig.add_subplot(gs[1, 0], sharex=axs[0]), fig.add_subplot(gs[2, 0], sharex=axs[0])]
    axm = fig.add_subplot(gs[:, 1])

    def style(ax):
        ax.grid(color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color("#bbbbbb")
        ax.tick_params(colors=INK2, labelsize=9)

    for ax in axs:
        style(ax)
        for lo, hi, _ in spans:  # 정답 라벨 구간 (회색 배경)
            ax.axvspan(max(lo - t0, 0), min(hi - t0, t[-1]), color="#d9d9d9", alpha=0.6, lw=0)

    axs[0].plot(t, sc * 100, color=INK2, lw=1.2)
    axs[0].axhline(RULE["score"] * 100, color=COL_RULE, lw=1.2, ls="--")
    axs[0].text(t[-1], RULE["score"] * 100 + 3, "rule line 35%", color=INK, fontsize=9, ha="right")
    axs[0].set_ylabel("match score (%)", color=INK, fontsize=10)
    axs[0].set_ylim(0, 105)

    if has_ai:
        axs[1].plot(t, ai, color=COL_AI, lw=1.2)
        axs[1].axhline(thr, color=INK2, lw=1.2, ls="--")
        axs[1].text(t[-1], thr + 0.01, f"AI line {thr:.2f}", color=INK, fontsize=9, ha="right", va="bottom")
        axs[1].set_ylabel("AI anomaly score", color=INK, fontsize=10)
    else:
        axs[1].text(0.5, 0.5, "scikit-learn not installed - rule only", transform=axs[1].transAxes,
                    ha="center", color=INK2)

    for yv, flag, col, lab in ((1, rf, COL_RULE, "rule"), (0, af, COL_AI, "AI")):
        axs[2].scatter(t[flag], np.full(flag.sum(), yv), marker="|", s=160, lw=1.6, color=col)
    axs[2].set_yticks([0, 1], ["AI", "rule"])
    axs[2].set_ylim(-0.6, 1.6)
    axs[2].set_xlabel("time (s)", color=INK, fontsize=10)
    axs[2].grid(axis="y", visible=False)

    style(axm)
    axm.plot(xy[:, 0], xy[:, 1], color="#b3b3b3", lw=1.2, zorder=1)
    both = rf & af
    for m, col, lab in ((rf & ~af, COL_RULE, f"rule only ({(rf & ~af).sum()})"),
                        (af & ~rf, COL_AI, f"AI only ({(af & ~rf).sum()})"),
                        (both, "#191919", f"both ({both.sum()})")):
        axm.scatter(xy[m, 0], xy[m, 1], s=22, color=col, edgecolors="white", linewidths=1, zorder=3, label=lab)
    axm.plot(*xy[0], marker="o", color="#008a17", ms=8, zorder=4, label="start")
    axm.set_aspect("equal", adjustable="datalim")
    axm.set_xlabel("x (m)", color=INK, fontsize=10)
    axm.set_ylabel("y (m)", color=INK, fontsize=10)
    axm.legend(loc="upper left", bbox_to_anchor=(0, -0.08), ncol=2, frameon=False, fontsize=9, markerscale=1.6)
    axm.set_title("flagged scans on path", color=INK, fontsize=11, loc="left")

    note = "  |  gray band = labeled problem" if spans else ""
    fig.suptitle(f"{name}: {len(rows)} scans  |  rule flagged {rf.sum()}  |  AI flagged "
                 f"{af.sum() if has_ai else '-'}{note}", x=0.01, ha="left", color=INK, fontsize=12)
    fig.savefig(png, dpi=130, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------- 실행
def main(argv=None):
    ap = argparse.ArgumentParser(description="녹화의 바퀴마다 규칙과 AI(IsolationForest)로 이상치를 검사하고 비교")
    ap.add_argument("files", nargs="+", help="녹화 파일 (walk*.csv, 여러 개 가능)")
    ap.add_argument("--train", nargs="+", default=["walk10", "walk17"],
                    help="AI가 '정상'으로 배울 녹화 이름 (기본: walk10 walk17)")
    ap.add_argument("--labels", default=os.path.join(os.path.dirname(HERE), "recordings", "labels.csv"),
                    help="정답 라벨 파일")
    ap.add_argument("--out", help="결과 폴더 (기본: 녹화와 같은 폴더)")
    a = ap.parse_args(argv)

    files = []
    for f in a.files:  # 윈도우 PowerShell은 *를 풀어주지 않아서 직접 풂
        hits = sorted(glob.glob(f)) if any(c in f for c in "*?[") else [f]
        files += [h for h in hits if os.path.basename(h).lower().startswith("walk")
                  and not h.lower().endswith(("_map.csv", "_traj.csv", "_features.csv"))]
    if not files:
        sys.exit("녹화 파일이 없어요")
    names = {os.path.splitext(os.path.basename(f))[0]: f for f in files}
    labels = load_labels(a.labels)

    # 1) 특징 만들기 (학습용 녹화가 목록에 없어도 같은 폴더에서 찾아 씀)
    feats = {}
    want = list(names) + [n for n in a.train if n not in names]
    for n in want:
        path = names.get(n) or os.path.join(os.path.dirname(files[0]), n + ".csv")
        if not os.path.exists(path):
            print(f"  ⚠ 학습용 녹화 {n}을 찾지 못해 빼고 진행")
            continue
        print(f"{n}: 위치 계산하며 특징 만드는 중...")
        feats[n] = scan_features(path)

    # 2) AI 학습: 학습용 녹화를 검사할 때는 그 녹화를 빼고 학습한 모델을 씀
    train = [n for n in a.train if n in feats]
    models = {}
    for key in [None] + train:
        rows = [r for n in train if n != key for r in feats[n]]
        models[key] = train_ai(rows) if rows else None
    if models[None] is None:
        print("  ⚠ scikit-learn이 없거나 학습용 녹화가 없어서 규칙으로만 검사해요"
              " (설치: pip install scikit-learn)")
    else:
        print(f"AI 학습: {'+'.join(train)} 의 {sum(len(feats[n]) for n in train)}바퀴, 기준 점수 {models[None][1]:.3f}")

    # 3) 녹화마다 검사
    summary = []
    for n, path in names.items():
        rows = feats[n]
        m = models.get(n if n in train else None)
        ai = ai_scores(m[0], rows) if m else None
        for k, r in enumerate(rows):
            r["rule"] = rule_flag(r)
            r["ai_score"] = round(float(ai[k]), 4) if m else None
            r["ai"] = int(ai[k] > m[1]) if m else None
        spans = labels.get(n, [])
        out_dir = a.out or os.path.dirname(path)
        os.makedirs(out_dir, exist_ok=True)
        base = os.path.join(out_dir, n)
        with open(base + "_features.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        plot(n, rows, spans, m[1] if m else None, base + "_quality.png")

        rf = np.array([r["rule"] for r in rows], bool)
        af = np.array([bool(r["ai"]) for r in rows], bool)
        lab = np.array([in_labels(r["t_s"], spans) for r in rows], bool)
        row = {"recording": n, "scans": len(rows), "rule": int(rf.sum()),
               "ai": int(af.sum()) if m else "", "both": int((rf & af).sum()) if m else "",
               "labeled": int(lab.sum()) if spans else "",
               "rule_recall": round(float(rf[lab].mean()), 3) if lab.any() else "",
               "ai_recall": round(float(af[lab].mean()), 3) if (lab.any() and m) else "",
               "trained_on": "+".join(t for t in train if t != n) if m else ""}
        summary.append(row)
        print(f"  {n}: {len(rows)}바퀴 | 규칙 {row['rule']}개 | AI {row['ai'] if m else '-'}개"
              + (f" | 라벨 구간 {row['labeled']}바퀴 중 규칙 {rf[lab].sum()}개, AI {af[lab].sum()}개 표시" if lab.any()
                 else ""))
        print(f"    저장: {base}_features.csv, {base}_quality.png")

    out = os.path.join(a.out or os.path.dirname(files[0]), "quality_summary.csv")
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)
    print(f"저장: {out}")


if __name__ == "__main__":
    main()
