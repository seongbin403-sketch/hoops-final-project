# -*- coding: utf-8 -*-
"""
Hoops 궤적 시뮬레이션 v2  (shot_sim.py 12-01 버전을 수정)
 
v1 대비 변경점
  1) 발사각: 이론 최적각(48.3/49.4/50.8/52.0°) -> 연습에서 찾은 실제 발사각(40/63/70/72°)
  2) 공기저항(항력) 추가: F = 0.5·ρ·Cd·A·v², 중점법(RK2) 시간적분 dt = 0.2 ms
  3) 공통 발사속도 분석: 발사부 속도(V%) 하나로 네 위치를 모두 넣을 수 있는 속도 범위
  4) 주행 연계: 로봇 방향(헤딩) 오차·정지 위치 오차에 따른 골 확률 (좌우 방향 판정 추가)
  5) 발사부 속도 고정(실제 운용) 반영: 고정 발사속도 v*를 실제 각도로부터 역추정
  6) 주행 오차·전압저하 분석은 v*와 위치별 모델 권장각(골 각도 구간 중앙) 기준
  7) 그래프 폰트 경로를 OS에 상관없이 찾도록 수정 (v1은 WSL 경로 고정)
 
위치 정의 (팀 확인 완료)
  규정집: X1~X4 = 3 / 3.5 / 2 / 2.5점, 거리는 발사궤적_이론식.pdf 추정값 83/61/46/38 cm.
  발사부 보고서 표 3의 이름(중앙 3점·코너 3점·중앙 2점·코너 2점)과 실제 발사각은
  "멀수록 낮은 각" 순서로 아래와 같이 대응시켰다 (팀 확인).
  발사부 속도(V%)는 경기 내내 고정하고 각도로만 위치를 맞췄다 (팀 확인).
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
 
# ---------------- 기하·물성 ----------------
g = 9.81
H0, YR = 0.15, 0.245                 # 발사 높이(가정), 림 높이 [m]
RR, R = 0.075, 0.021                 # 림 반지름, 공 반지름 [m]
BB_OFF, BB_BOT, BB_TOP = 0.093, 0.22, 0.40   # 림 중심->백보드 면, 백보드 하단/상단 높이 [m]
AIM_Y = (YR + BB_TOP) / 2            # 기준 조준 높이(백보드 면) = 32.25 cm
RHO, CD = 1.2, 0.47                  # 공기밀도 [kg/m³], 구 항력계수
M_BALL = 0.0037                      # 공 질량 [kg] (v1 고찰의 값, 실측 필요)
A_BALL = np.pi * R ** 2
DT = 2e-4                            # 적분 간격 [s]
LAT_TOL = RR - R                     # 좌우 허용 편차: 공 전체가 림 안 = 5.4 cm
 
# 위치: 규정 이름 -> (림까지 거리 xt[m], 점수, 실제 발사각[°], 발사부 보고서 이름, v1 이론각[°])
POS = {
    "X1": (0.83, 3.0, 40.0, "중앙 3점", 48.3),
    "X2": (0.61, 3.5, 63.0, "코너 3점", 49.4),
    "X3": (0.46, 2.0, 70.0, "중앙 2점", 50.8),
    "X4": (0.38, 2.5, 72.0, "코너 2점", 52.0),
}
SIG_V, SIG_TH = 0.01, 0.5            # 발사 오차 1σ: 속도 1 %, 각도 0.5° (v1과 동일)
DROPS = [0, 5, 10, 15, 20, 25, 30]    # 2분 끝 시점 전압 저하 [%]
T_END, N_MC = 120, 2000
MODELS = {"v∝V": lambda vr: vr, "v∝√V": np.sqrt}
HEAD_SIG = [0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0]   # 헤딩 오차 1σ [°]
POS_SIG = [0.0, 0.01, 0.02]                     # 정지 위치 오차 1σ [m] (전후·좌우 각각)
 
 
# ---------------- 궤적 적분 + 골 판정 (벡터화) ----------------
def shoot(v, th_deg, xt, drag=True, keep=False):
    """v, th_deg, xt: 같은 길이의 배열(또는 스칼라). 반환: 골 여부 bool 배열.
    판정(v1과 같은 규칙): 앞림에 닿으면 실패 / 림 높이로 내려올 때 앞림을 넘었으면 골 /
    백보드 면에 닿을 때 높이가 림~백보드 상단이면 골(뱅크) / 그 밖은 실패."""
    v, th, xt = np.broadcast_arrays(np.atleast_1d(np.asarray(v, float)),
                                    np.radians(np.atleast_1d(np.asarray(th_deg, float))),
                                    np.atleast_1d(np.asarray(xt, float)))
    n = v.size
    x = np.zeros(n); y = np.full(n, H0)
    vx = v * np.cos(th); vy = v * np.sin(th)
    xf = xt - RR; xb = xt + BB_OFF - R
    res = np.zeros(n, np.int8)                  # 0 미정, 1 골, -1 실패
    kd = 0.5 * RHO * CD * A_BALL / M_BALL if drag else 0.0
    path = [(x.copy(), y.copy())] if keep else None
    for _ in range(int(3.0 / DT)):
        und = res == 0
        if not und.any():
            break
        sp = np.hypot(vx, vy)
        ax1, ay1 = -kd * sp * vx, -g - kd * sp * vy
        vxm, vym = vx + ax1 * DT / 2, vy + ay1 * DT / 2
        spm = np.hypot(vxm, vym)
        nvx = vx - kd * spm * vxm * DT
        nvy = vy + (-g - kd * spm * vym) * DT
        nx = x + vxm * DT; ny = y + vym * DT
        # 앞림 접촉
        hit = und & (np.hypot(nx - xf, ny - YR) < R)
        res[hit] = -1
        # 림 높이로 하강 통과
        down = (res == 0) & (y >= YR) & (ny < YR) & (nvy < 0)
        if down.any():
            f = (y - YR) / np.where(y - ny == 0, 1, y - ny)
            xc = x + f * (nx - x)
            res[down & (xc - R >= xf)] = 1
            res[down & (xc - R < xf)] = -1
        # 백보드 면 도달
        bb = (res == 0) & (nx >= xb)
        res[bb & (ny >= YR) & (ny <= BB_TOP)] = 1
        res[bb & ~((ny >= YR) & (ny <= BB_TOP))] = -1
        res[(res == 0) & (ny < 0)] = -1
        x, y, vx, vy = nx, ny, nvx, nvy
        if keep:
            path.append((x.copy(), y.copy()))
    res[res == 0] = -1
    if keep:
        return res == 1, path
    return res == 1
 
 
def aim_speed(xt, th, drag=True):
    """공이 백보드 면에서 AIM_Y 높이를 지나는 발사속도(이분법)."""
    xb = xt + BB_OFF - R
    lo, hi = 1.0, 8.0
    for _ in range(40):
        mid = (lo + hi) / 2
        yb = height_at(mid, th, xb, drag)
        lo, hi = (mid, hi) if yb < AIM_Y else (lo, mid)
    return (lo + hi) / 2
 
 
def height_at(v, th, xq, drag=True):
    th = np.radians(th); x, y = 0.0, H0; vx, vy = v * np.cos(th), v * np.sin(th)
    kd = 0.5 * RHO * CD * A_BALL / M_BALL if drag else 0.0
    while x < xq:
        sp = np.hypot(vx, vy); vxm = vx - kd * sp * vx * DT / 2; vym = vy + (-g - kd * sp * vy) * DT / 2
        spm = np.hypot(vxm, vym)
        x += vxm * DT; y += vym * DT
        vx -= kd * spm * vxm * DT; vy += (-g - kd * spm * vym) * DT
        if y < -1:
            return -1.0
    return y
 
 
def window(xt, th, drag=True, vs=np.linspace(1.5, 6.0, 4501)):
    ok = shoot(vs, np.full_like(vs, th), np.full_like(vs, xt), drag)
    return (vs[ok].min(), vs[ok].max()) if ok.any() else (np.nan, np.nan)
 
 
def angle_window(xt, v, drag=True, ths=np.arange(20, 85.001, 0.05)):
    ok = shoot(np.full_like(ths, v), ths, np.full_like(ths, xt), drag)
    return (ths[ok].min(), ths[ok].max()) if ok.any() else (np.nan, np.nan), ths, ok
 
 
def p_goal(v0, th, xt, rng, n=N_MC, sig_head=0.0, sig_pos=0.0, drag=True):
    """발사 오차 + (선택) 헤딩/위치 오차를 넣은 몬테카를로 골 확률."""
    v = v0 * (1 + SIG_V * rng.standard_normal(n))
    a = th + SIG_TH * rng.standard_normal(n)
    ex = sig_pos * rng.standard_normal(n)            # 전후 위치 오차 -> 거리 변화
    ey = sig_pos * rng.standard_normal(n)            # 좌우 위치 오차
    psi = np.radians(sig_head * rng.standard_normal(n))
    d = xt + ex
    ok_plane = shoot(v, a, d, drag)
    lat = d * np.tan(psi) + ey                       # 림 위치에서 좌우 편차
    return np.mean(ok_plane & (np.abs(lat) < LAT_TOL))
 
 
# ---------------- 자가검사 ----------------
def selftest():
    # 항력 0이면 해석해와 같아야 함 (식 ③): y(x) = h + x tanθ - g x²/(2 v² cos²θ)
    v, th, xq = 3.0, 45.0, 0.6
    exact = H0 + xq * np.tan(np.radians(th)) - g * xq ** 2 / (2 * v ** 2 * np.cos(np.radians(th)) ** 2)
    assert abs(height_at(v, th, xq, drag=False) - exact) < 2e-3
    # v1 결과 재현 (항력 없음, 이론각): X1 허용 속도저하 9.9 %
    xt, th = 0.83, 48.3
    vn = aim_speed(xt, th, drag=False); lo, _ = window(xt, th, drag=False)
    assert abs((1 - lo / vn) * 100 - 9.9) < 0.3, (vn, lo)
    # 기준 조준 속도는 골, 크게 약하면 실패
    for p, (xt, _, th, *_r) in POS.items():
        vn = aim_speed(xt, th)
        assert shoot(vn, th, xt)[0] and not shoot(vn * 0.7, th, xt)[0], p
    print("selftest OK", file=sys.stderr)
 
 
def set_font():
    for name in ["Malgun Gothic", "Noto Sans CJK KR", "AppleGothic", "NanumGothic"]:
        if any(name == f.name for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name; break
    plt.rcParams["axes.unicode_minus"] = False
 
 
C4 = ["#257de0", "#f47230", "#00b894", "#f2a600"]   # 범주 색 4개 (검증된 순서)
MK = ["o", "s", "^", "D"]
 
 
# ---------------- 메인 ----------------
def main(out):
    selftest()
    rng = np.random.default_rng(0)
    R_ = {}
 
    # A. 위치별 속도 허용범위: v1(이론각, 무저항) vs v2(실제각, 항력)
    A = []
    for p, (xt, pts, th, nm, th1) in POS.items():
        v1n = aim_speed(xt, th1, False); v1lo, v1hi = window(xt, th1, False)
        nd_n = aim_speed(xt, th, False); nd_lo, nd_hi = window(xt, th, False)
        vn = aim_speed(xt, th, True); lo, hi = window(xt, th, True)
        A.append(dict(pos=p, name=nm, xt=xt, pts=pts, th1=th1, th=th,
                      v1n=v1n, v1lo=v1lo, v1hi=v1hi, v1tol=(1 - v1lo / v1n) * 100,
                      ndn=nd_n, ndlo=nd_lo, ndhi=nd_hi, ndtol=(1 - nd_lo / nd_n) * 100,
                      vn=vn, lo=lo, hi=hi, tol=(1 - lo / vn) * 100, up=(hi / vn - 1) * 100))
    R_["A"] = A
 
    # B. 공통 발사속도: 네 위치 창의 교집합
    lo_c = max(a["lo"] for a in A); hi_c = min(a["hi"] for a in A)
    v_common = (lo_c + hi_c) / 2 if lo_c < hi_c else np.nan
    R_["B"] = (lo_c, hi_c, v_common)
 
    # 기준 발사속도: 실제로는 발사부 속도(V%)를 고정하고 각도로만 위치를 맞췄다.
    # 고정 속도 v*는 '연습에서 찾은 실제 각도 4개가 모두 골 구간 안에 들도록' 역추정한다:
    # 각 위치에서 실제 각도와 골 각도 구간 경계 사이의 여유(안이면 +, 밖이면 −)를 구하고,
    # 네 위치 중 가장 작은 여유가 최대가 되는 속도를 v*로 둔다.
    def segs_at(xt, v):
        _, ths, ok = angle_window(xt, v, ths=np.arange(20, 85.001, 0.05))
        sg, st = [], None
        for t, o in zip(ths, ok):
            if o and st is None: st = t
            if not o and st is not None: sg.append((st, pv)); st = None
            pv = t
        if st is not None: sg.append((st, pv))
        return sg
    def margin(sg, th):
        if not sg: return -90.0
        best = -90.0
        for lo, hi in sg:
            m = min(th - lo, hi - th) if lo <= th <= hi else -min(abs(th - lo), abs(th - hi))
            best = max(best, m)
        return best
    def seg_center(xt, v, th_ref):
        sg = segs_at(xt, v)
        lo, hi = max(sg, key=lambda q: margin([q], th_ref))
        return (lo + hi) / 2, (lo, hi)
    fit = []
    for v in np.arange(3.00, 3.401, 0.005):
        ms = [margin(segs_at(a["xt"], v), a["th"]) for a in A]
        fit.append((v, min(ms), ms))
    v_star, mmin, _ = max(fit, key=lambda f: f[1])
    R_["FIT"] = fit; R_["V_STAR"] = (v_star, mmin)
    base_v = {a["pos"]: v_star for a in A}
    th_model = {}
    for a in A:
        c, (lo, hi) = seg_center(a["xt"], v_star, a["th"])
        th_model[a["pos"]] = c; a["th_model"] = c; a["th_win"] = (lo, hi)
    # 실제 각도 그대로 v*로 쏠 때의 골 확률(발사 오차 포함)
    R_["P_actual"] = {a["pos"]: p_goal(v_star, a["th"], a["xt"], rng) for a in A}
    R_["P_model"] = {a["pos"]: p_goal(v_star, th_model[a["pos"]], a["xt"], rng) for a in A}
 
    # B2. 발사속도를 하나로 고정할 때 위치별로 골이 되는 발사각 구간 (각도로 맞추는 경우)
    B2 = []
    for v in [3.0, 3.2, 3.4, 3.6, 3.8]:
        row = dict(v=v)
        for a in A:
            _, ths, ok = angle_window(a["xt"], v)
            segs, start = [], None
            for t, o in zip(ths, ok):
                if o and start is None: start = t
                if not o and start is not None: segs.append((start, prev)); start = None
                prev = t
            if start is not None: segs.append((start, prev))
            row[a["pos"]] = segs
        B2.append(row)
    R_["B2"] = B2
 
    # C. 기준 속도에서 허용 발사각 범위
    C = []
    for a in A:
        _, ths, ok = angle_window(a["xt"], base_v[a["pos"]])
        i0 = int(np.argmin(np.abs(ths - a["th_model"])))          # 실제 각도가 속한 연속 구간
        if ok[i0]:
            i1 = i0
            while i1 > 0 and ok[i1 - 1]: i1 -= 1
            i2 = i0
            while i2 < len(ok) - 1 and ok[i2 + 1]: i2 += 1
            tlo, thi = ths[i1], ths[i2]
        else:
            tlo = thi = np.nan
        C.append(dict(pos=a["pos"], th=a["th_model"], th_act=a["th"], v=base_v[a["pos"]], tlo=tlo, thi=thi,
                      minus=a["th_model"] - tlo, plus=thi - a["th_model"]))
    R_["C"] = C
 
    # D. 주행 연계: 헤딩/위치 오차 민감도 (기준 속도, 발사 오차 포함)
    D = []
    for sp in POS_SIG:
        for sh in HEAD_SIG:
            row = dict(pos_sig=sp * 100, head_sig=sh)
            for a in A:
                row[a["pos"]] = p_goal(base_v[a["pos"]], a["th_model"], a["xt"], rng, sig_head=sh, sig_pos=sp)
            D.append(row)
    R_["D"] = D
    # 좌우만 볼 때 90 % 확률에 필요한 헤딩 1σ (해석): P(|xt·tanψ|<LAT_TOL)=0.9
    R_["D_need"] = {a["pos"]: np.degrees(np.arctan(LAT_TOL / a["xt"])) / 1.645 for a in A}
    R_["D_max"] = {a["pos"]: np.degrees(np.arctan(LAT_TOL / a["xt"])) for a in A}
 
    # E. 전압저하 -> 기대득점 (헤딩·위치 오차 없음, 발사 오차만)
    times = np.arange(0, T_END + 1, 10)
    shot_t = (np.arange(10) + 0.5) * 12
    E_rows, E_exp = [], {}
    for m, f in MODELS.items():
        for d in DROPS:
            for a in A:
                P = []
                for t in times:
                    vr = 1 - d / 100 * t / T_END
                    pr = p_goal(base_v[a["pos"]] * f(vr), a["th_model"], a["xt"], rng, n=N_MC // 2)
                    P.append(pr); E_rows.append((m, d, a["pos"], int(t), vr * 100, f(vr) * 100, pr))
                Ps = np.interp(shot_t, times, P)
                E_exp[(m, d, a["pos"])] = (Ps.mean(), a["pts"] * Ps.sum())
        print("done", m, file=sys.stderr)
    R_["E_rows"], R_["E_exp"] = E_rows, E_exp
    # 기준 속도 대비 골이 끊기는 속도 비율 (전압저하 허용폭)
    R_["E_tol"] = {}
    for a in A:
        vs = np.linspace(2.0, base_v[a["pos"]], 2001)
        ok = shoot(vs, np.full_like(vs, a["th_model"]), np.full_like(vs, a["xt"]))
        R_["E_tol"][a["pos"]] = (1 - vs[ok].min() / base_v[a["pos"]]) * 100
 
    save_figs(out, R_, base_v)
    save_xlsx(out, R_, base_v)
    return R_
 
 
def save_xlsx(out, R_, base_v):
    from openpyxl import Workbook
    from openpyxl.styles import Font, Alignment, PatternFill
    from openpyxl.drawing.image import Image as XLImage
    wb = Workbook(); ws = wb.active; ws.title = "가정·변경점"
    A, (lo_c, hi_c, vc) = R_["A"], R_["B"]
    rows = [["항목", "v2 값", "v1 값 / 비고"],
            ["궤적 모델", "질점 + 공기저항(항력 ∝ v²), RK2 적분 dt=0.2 ms", "질점 포물선, 공기저항 무시"],
            ["공기밀도 / 항력계수", f"{RHO} kg/m³ / {CD} (매끈한 구)", "—"],
            ["공 지름 / 질량", f"{2*R*1000:.0f} mm / {M_BALL*1000:.1f} g", "질량 실측 필요"],
            ["발사 높이 / 림 높이", f"{H0*100:.0f} cm / {YR*100:.1f} cm", "발사 높이는 가정값"],
            ["백보드", "림 중심 뒤 9.3 cm, 높이 22~40 cm", "v1과 같음"],
            ["림까지 거리", "X1 83 / X2 61 / X3 46 / X4 38 cm", "경기장 그림 축척 추정값 (실측 필요)"],
            ["발사각", "X1 40° / X2 63° / X3 70° / X4 72° (발사부 보고서 표 3)", "v1: 이론 최적각 48.3/49.4/50.8/52.0°"],
            ["위치 대응", "X1=중앙 3점, X2=코너 3점, X3=중앙 2점, X4=코너 2점 (멀수록 낮은 각)", "문서마다 X 번호가 달라 대응시킴"],
            ["골 판정", "앞림 접촉=실패, 앞림 넘어 림 높이로 하강=골, 백보드(림~40 cm) 맞고 하강=골", "v1과 같음"],
            ["좌우 판정(추가)", f"림 위치에서 좌우 편차 < {LAT_TOL*100:.1f} cm (=림 반지름-공 반지름)", "v1은 좌우 무시(2D)"],
            ["발사 오차", f"속도 1σ={SIG_V*100:.0f} %, 각도 1σ={SIG_TH}°, 몬테카를로 {N_MC}회", "v1과 같음(1000회)"],
            ["주행 오차(추가)", "헤딩 1σ 0~5°, 정지 위치 1σ 0/1/2 cm(전후·좌우 각각)", "—"],
            ["기준 발사속도", f"고정 속도 v* = {R_['V_STAR'][0]:.2f} m/s (실제 각도 4개가 모두 골 구간에 들도록 역추정)", "실제로 발사부 속도는 고정, 각도로만 위치를 맞춤. v1은 위치마다 다른 조준 속도"],
            ["민감도 분석 각도", "v*에서 위치별 골 각도 구간의 중앙(모델 권장각)", "주행 오차·전압 저하 분석에 사용"],
            ["전압 저하", "2분 동안 선형 V(t)=V0(1−d·t/120), v∝V 또는 v∝√V", "v1과 같음"]]
    for r in rows: ws.append(r)
    for c in "ABC": ws.column_dimensions[c].width = {"A": 20, "B": 70, "C": 50}[c]
    for c in ws[1]: c.font = Font(bold=True)
 
    ws = wb.create_sheet("A 속도 허용범위")
    ws.append(["위치", "보고서 이름", "거리(cm)", "점수",
               "v1 각도(°)", "v1 조준속도", "v1 최소", "v1 허용저하(%)",
               "실제 각도(°)", "무저항 조준속도", "무저항 허용저하(%)",
               "항력 조준속도", "항력 최소", "항력 최대", "항력 허용저하(%)", "항력 허용증가(%)"])
    for a in A:
        ws.append([a["pos"], a["name"], a["xt"] * 100, a["pts"], a["th1"], round(a["v1n"], 3), round(a["v1lo"], 3), round(a["v1tol"], 1),
                   a["th"], round(a["ndn"], 3), round(a["ndtol"], 1),
                   round(a["vn"], 3), round(a["lo"], 3), round(a["hi"], 3), round(a["tol"], 1), round(a["up"], 1)])
    ws.append([]); ws.append(["공통 속도창(항력)", f"{lo_c:.3f} ~ {hi_c:.3f} m/s", "중앙", round(vc, 3)])
 
    ws = wb.create_sheet("B 고정속도 추정")
    ws.append(["발사속도(m/s)"] + [f"{p} 실제각 여유(°)" for p in POS] + ["최소 여유(°)"])
    for v, mm, ms in R_["FIT"]:
        ws.append([round(v, 3)] + [round(m, 2) for m in ms] + [round(mm, 2)])
    ws.append([]); ws.append(["v*", round(R_["V_STAR"][0], 3), "여유 = 실제 각도와 골 각도 구간 경계 사이 거리(안 +, 밖 −)"])
    ws.append(["위치", "실제 각도", "v*에서 골 각도 구간", "구간 중앙(모델 권장각)", "실제각 골확률(발사오차 포함)", "권장각 골확률"])
    for a in A:
        ws.append([a["pos"], a["th"], f"{a['th_win'][0]:.1f}~{a['th_win'][1]:.1f}", round(a["th_model"], 1), round(R_["P_actual"][a["pos"]], 3), round(R_["P_model"][a["pos"]], 3)])
 
    ws = wb.create_sheet("B 속도고정시 각도")
    ws.append(["발사속도(m/s)"] + [f"{p} 골 각도 구간(°)" for p in POS])
    for r in R_["B2"]:
        ws.append([r["v"]] + [" / ".join(f"{a:.1f}~{b:.1f}" for a, b in r[p]) or "없음" for p in POS])
 
    ws = wb.create_sheet("C 각도 허용범위")
    ws.append(["위치", "모델 권장각(°)", "실제 각도(°)", "기준 속도(m/s)", "골 최소각(°)", "골 최대각(°)", "−여유(°)", "+여유(°)"])
    for c in R_["C"]:
        ws.append([c["pos"], round(c["th"], 1), c["th_act"], round(c["v"], 3), round(c["tlo"], 2), round(c["thi"], 2), round(c["minus"], 2), round(c["plus"], 2)])
 
    ws = wb.create_sheet("D 주행오차 민감도")
    ws.append(["정지위치 1σ(cm)", "헤딩 1σ(°)"] + [f"{p} 골확률" for p in POS])
    for r in R_["D"]:
        ws.append([r["pos_sig"], r["head_sig"]] + [round(r[p], 3) for p in POS])
    ws.append([])
    ws.append(["위치", "좌우만 볼 때 최대 허용 헤딩(°)", "좌우 90 % 성공에 필요한 헤딩 1σ(°)"])
    for p in POS:
        ws.append([p, round(R_["D_max"][p], 2), round(R_["D_need"][p], 2)])
 
    ws = wb.create_sheet("E 기대득점(10발)")
    ws.append(["모델", "2분 후 전압저하(%)"] + [f"{p} 평균확률" for p in POS] + [f"{p} 기대득점" for p in POS] + ["최고 위치"])
    for m in MODELS:
        for d in DROPS:
            pr = [round(R_["E_exp"][(m, d, p)][0], 3) for p in POS]
            sc = [round(R_["E_exp"][(m, d, p)][1], 2) for p in POS]
            ws.append([m, d] + pr + sc + [list(POS)[int(np.argmax(sc))]])
    ws.append([]); ws.append(["위치", "v*·모델 권장각 기준 허용 속도저하(%)"])
    for p in POS: ws.append([p, round(R_["E_tol"][p], 1)])
 
    ws = wb.create_sheet("E 원자료")
    ws.append(["모델", "2분 후 전압저하(%)", "위치", "시간(s)", "전압(%)", "발사속도(%)", "골 확률"])
    for r in R_["E_rows"]:
        ws.append([r[0], r[1], r[2], r[3], round(r[4], 1), round(r[5], 1), round(r[6], 3)])
 
    ws = wb.create_sheet("그림")
    for i, fn in enumerate(["fig1_궤적.png", "fig2_속도창.png", "fig3_주행오차.png", "fig4_기대득점.png"]):
        pth = os.path.join(out, fn)
        if os.path.exists(pth):
            im = XLImage(pth); im.width, im.height = im.width * 0.45, im.height * 0.45
            ws.add_image(im, f"A{1 + i * 32}")
    wb.save(os.path.join(out, "궤적시뮬_v2_결과.xlsx"))
 
 
def save_figs(out, R_, base_v):
    set_font()
    A, (lo_c, hi_c, vc) = R_["A"], R_["B"]
    # 그림 1: 실제 발사각 + 기준 속도 궤적 (항력 유/무)
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.5))
    for ax, a in zip(axs.flat, A):
        v = base_v[a["pos"]]
        for drag, ls, lab in [(False, "--", "공기저항 무시"), (True, "-", "공기저항 포함")]:
            ok, path = shoot(v, a["th"], a["xt"], drag, keep=True)
            xs = np.array([q[0][0] for q in path]); ys = np.array([q[1][0] for q in path])
            ax.plot((xs - a["xt"]) * 100, ys * 100, ls, color="#257de0" if drag else "#9c9c9c", lw=2,
                    label=f"{lab}: {'골' if ok[0] else '실패'}")
        ax.plot([-RR * 100, RR * 100], [YR * 100] * 2, color="#ec4647", lw=3)
        ax.plot([BB_OFF * 100] * 2, [BB_BOT * 100, BB_TOP * 100], color="#191919", lw=4)
        ax.set_xlim(-a["xt"] * 100 - 3, 14); ax.set_ylim(0, 75)
        ax.set_title(f"{a['pos']} {a['name']} ({a['pts']}점, {a['xt']*100:.0f} cm) · 실제 각도 {a['th']:.0f}°, v* {v:.2f} m/s", fontsize=10)
        ax.set_xlabel("림 중심 기준 수평위치 [cm]"); ax.set_ylabel("높이 [cm]"); ax.grid(alpha=.25); ax.legend(fontsize=8, loc="upper left")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig1_궤적.png"), dpi=150); plt.close(fig)
 
    # 그림 2: 위치별 골 속도창 (v1 vs v2) + 공통 속도창
    fig, ax = plt.subplots(figsize=(9, 4.2))
    for i, a in enumerate(A):
        ax.plot([a["v1lo"], a["v1hi"]], [i + 0.15] * 2, color="#9c9c9c", lw=7, solid_capstyle="butt")
        ax.plot([a["lo"], a["hi"]], [i - 0.15] * 2, color="#257de0", lw=7, solid_capstyle="butt")
        ax.text(a["v1hi"] + 0.03, i + 0.15, f"v1 {a['th1']}°, 무저항", va="center", fontsize=8, color="#666666")
        ax.text(a["hi"] + 0.03, i - 0.15, f"v2 {a['th']:.0f}°, 항력", va="center", fontsize=8, color="#191919")
 
    vs_ = R_["V_STAR"][0]
    ax.axvline(vs_, color="#191919", lw=1.2, ls=":")
    ax.text(vs_ + 0.02, -0.62, f"추정 고정 발사속도 v* = {vs_:.2f} m/s (실제 각도 4개가 모두 골 구간에 드는 속도)", fontsize=8, color="#191919")
    ax.set_yticks(range(len(A))); ax.set_yticklabels([f"{a['pos']} {a['name']}\n({a['xt']*100:.0f} cm)" for a in A])
    ax.set_xlabel("발사속도 [m/s] (막대 = 골이 되는 범위)"); ax.grid(axis="x", alpha=.25); ax.set_ylim(len(A) - 0.5, -0.85)
    ax.set_xlim(2.0, max(a["hi"] for a in A) + 0.6)
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig2_속도창.png"), dpi=150); plt.close(fig)
 
    # 그림 3: 헤딩 오차 1σ에 따른 골 확률 (정지 위치 1σ = 1 cm)
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, sp in zip(axs, [0.0, 1.0]):
        rows = [r for r in R_["D"] if abs(r["pos_sig"] - sp) < 1e-9]
        hs = [r["head_sig"] for r in rows]
        for k, p in enumerate(POS):
            ys = [r[p] * 100 for r in rows]
            ax.plot(hs, ys, marker=MK[k], color=C4[k], lw=2, ms=7, label=f"{p} ({POS[p][0]*100:.0f} cm)")
            ax.annotate(p, (hs[-1], ys[-1]), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8, color="#191919")
        ax.set_title(f"정지 위치 오차 1σ = {sp:.0f} cm", fontsize=10); ax.set_xlabel("로봇 헤딩 오차 1σ [°]"); ax.grid(alpha=.25)
        ax.set_xlim(-0.2, 5.6)
    axs[0].set_ylabel("골 확률 [%]"); axs[0].legend(fontsize=8, loc="lower left")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig3_주행오차.png"), dpi=150); plt.close(fig)
 
    # 그림 4: 전압저하별 10발 기대득점
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, m in zip(axs, MODELS):
        for k, p in enumerate(POS):
            ys = [R_["E_exp"][(m, d, p)][1] for d in DROPS]
            ax.plot(DROPS, ys, marker=MK[k], color=C4[k], lw=2, ms=7, label=f"{p} ({POS[p][1]}점)")
        ax.set_title(f"10발 기대득점 — {m}", fontsize=10); ax.set_xlabel("2분 후 전압 저하 [%]"); ax.grid(alpha=.25)
    axs[0].set_ylabel("기대 득점 (점수 × 골 수)"); axs[0].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig4_기대득점.png"), dpi=150); plt.close(fig)
 
 
if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
    R_ = main(out)
    for a in R_["A"]:
        print("%s %s th=%.0f | v1 tol %.1f%% | nodrag tol %.1f%% | drag vn=%.3f lo=%.3f hi=%.3f tol=%.1f%% up=%.1f%%" % (
            a["pos"], a["name"], a["th"], a["v1tol"], a["ndtol"], a["vn"], a["lo"], a["hi"], a["tol"], a["up"]))
    print("common", R_["B"]); print("VSTAR", R_["V_STAR"]); print("thmodel", {a["pos"]: (round(a["th_model"],1), a["th_win"]) for a in R_["A"]}); print("Pact", R_["P_actual"], "Pmodel", R_["P_model"])
    for r in R_["B2"]: print("B2", r)
    for c in R_["C"]: print("angle", c)
    print("need", R_["D_need"], "max", R_["D_max"])
    for r in R_["D"]: print(r)
    print("Etol", R_["E_tol"])
    for m in MODELS:
        for d in DROPS: print(m, d, {p: round(R_["E_exp"][(m, d, p)][1], 2) for p in POS})
