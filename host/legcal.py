#!/usr/bin/env python3
import json, math, os, signal, sys, threading, time, traceback, urllib.request
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import legff

B = "http://127.0.0.1:8790"
CID = "claude-legcal"
RATIO = 9.0
MODE = sys.argv[1] if len(sys.argv) > 1 else "normal"
if MODE == "saveref":
    CID = "claude-legcal-ref"
REP = int(os.environ.get("LEGCAL_REP", "3"))
SCALE = float(os.environ.get("LEGCAL_SCALE", "1"))
KP, KD = 12.0, 0.15
OFFSETS = os.path.expanduser("~/joint_offsets.json")
SPEEDS = os.path.expanduser("~/joint_speed.json")
CALS = os.path.expanduser("~/joint_cal.json")
REF = os.path.expanduser("~/joint_ref.json")
REF_TOL = 15.0
ENC_N = 16384
ENC_SIGN = -1
SES_TOL_SRV = 3.0
SES_TOL_BOOT = 5.0
UPTIME_WRAP = 65536
PAIR_TOL = 0.10
STILL_TOL = 0.05
NEAR_SKIP = 3.0

JOINTS = {
    3: dict(name="膝", S=+1.0, half=57.0734, travel=120.0, v=3.0, thr=1.0, skip=55.0),
    1: dict(name="ボディ", S=-1.0, half=48.0, travel=120.0, v=3.0, thr=1.0, skip=60.0),
    2: dict(name="股", S=-1.0, half=70.0, travel=140.0, v=3.0, thr=1.0, skip=105.0),
}
ORDER = (3, 1, 2)
POSE = {3: -129.12, 1: 0.0, 2: -36.87}
POSE_STOP = {3: -48.90, 1: -48.0, 2: -110.0}
POSE_ORDER = (2, 3, 1)
POSE_ORDER_REF = (1, 2, 3)
MOVE_V = 3.0
MOVE_V_MIN = 0.05
FOOT_V = 40.0
FOOT_DT = 0.02
FOOT_T_MAX = 9.5
JT_SPEED_RATE = 1.0
CAL_NOW = {}
POSE_BODY_V = 3.0
POSE_BODY_THR = 1.0
POSE_ON = os.environ.get("LEGCAL_POSE", "1") != "0"
VSLOW = 0.0
SKIP_DEG = 15.0
KNEE_CLOSE_BACK = 0.03

V_MOVE = 3.0
V_PROBE = 1.5
V_SEEK = 0.5
THR_SEEK = 0.5
V_SLOW = 0.5
BACK = 0.30
BACK_FAST = 1.2
EMA_SEEK = 0.4
EMA_FAST = 0.08
SEEK_OVER = 0.6
D_LIST = (0.10, 0.16, 0.22, 0.28)
F_MAX = 1.2
SEEK_BACK = 0.05
F_MIN = 0.08
I_SOFT = 6.5
I_HOLD = 7.6
I_WIN = 0.15
REST_TAU = 0.10
REST_MORE = 3.0
SPEED_LIST = (3.0, 4.5, 6.0, 8.0, 10.0, 13.0, 16.0, 20.0, 25.0, 30.0, 35.0)
SPEED_HITS = 3
SPEED_FROM = 30.0
PEAK_LIMIT = 6.0
EARLY_LIMIT = 3.0
PEAK_OK = 4.0
DIST_EARLY = 8.0
SPEED_MARGIN = 0.8

deg = lambda r: r / RATIO * 180 / math.pi
rad = lambda d: math.radians(d) * RATIO


class Abort(Exception):
    pass


class Stop(Exception):
    pass


class Refuse(Exception):
    pass


class UserStop(BaseException):
    pass


def get(p):
    return json.load(urllib.request.urlopen(B + p, timeout=2))


def post(a, **pr):
    req = urllib.request.Request(B + "/api/cmd", data=json.dumps({"action": a, "params": pr}).encode(),
                                 headers={"Content-Type": "application/json"})
    r = json.load(urllib.request.urlopen(req, timeout=3))
    if not r.get("ok"):
        raise Abort("%s が断られた: %s" % (a, r.get("err")))
    return r


def okey(n, j):
    return "%d@%.3f" % (n, j["v"])


def load(path):
    try:
        return json.load(open(path))
    except Exception:
        return {}


def save(path, d):
    json.dump(d, open(path, "w"), ensure_ascii=False, indent=1)


st = {"s": None, "t": 0.0, "seq": 0}
stop = False
ARMED = []
REST = {}
RETURNING = [False]
TO_REF = [False]
USR1_MARK = "（画面の操作：止める = TERM・起動時姿勢へ戻して切る = USR1）"


def on_term(signum, frame):
    if RETURNING[0]:
        print("  （止めるが来たが、もう戻している）")
        return
    RETURNING[0] = True
    raise UserStop("画面の「止める」")


def on_usr1(signum, frame):
    if RETURNING[0]:
        print("  （起動時姿勢へ戻すが来たが、もう戻している）")
        return
    RETURNING[0] = True
    TO_REF[0] = True
    raise UserStop("画面の「起動時姿勢へ戻して切る」")
IQ = {}


def hb():
    while not stop:
        try:
            s = get("/api/state?since=%d&cid=%s" % (st["seq"], CID))
            st["s"] = s; st["t"] = time.time(); st["seq"] = s.get("seq", st["seq"])
        except Exception as e:
            print("  読み出し失敗:", e)
        time.sleep(0.05)


def ax(n):
    return next(a for a in st["s"]["axes"] if a["node"] == n)


def pos(a):
    return a["pos_true"] if a.get("pos_true") is not None else a["pos"]


def tau(a):
    return (a.get("kt") or 0.30) * (a.get("iq") or 0.0)


def go(n, p, v):
    post("set", node=n, glide=v, p=p)


def hold_here(why):
    for n in ARMED:
        try:
            post("here", node=n)
        except Exception as e:
            print("  軸%d を止める指令が送れない %s" % (n, e))
    raise Abort(why)


def sample(guard=True, limit=None):
    time.sleep(0.05)
    if time.time() - st["t"] > 0.6:
        if MODE == "saveref":
            raise Refuse("サーバの状態が 0.6 s 読めない")
        print("!! 非常停止: 状態が 0.6 s 読めない")
        try:
            post("estop")
        except Exception:
            pass
        raise Stop("状態が読めない")
    now = time.time()
    for n in ARMED:
        a = ax(n)
        if not a.get("armed"):
            raise Stop("軸%d の通電が落ちた: %s" % (n, st["s"].get("note")))
        IQ.setdefault(n, []).append((now, abs(a.get("iq") or 0.0)))
        IQ[n] = [x for x in IQ[n] if x[0] >= now - I_WIN]
        m = sum(x[1] for x in IQ[n]) / len(IQ[n])
        lim = limit if limit else I_SOFT
        if guard and len(IQ[n]) >= 2 and m > lim:
            hold_here("軸%d の電流 %.2f A（%.2f s の平均・上限 %.1f A）。その場で止めた" % (n, m, I_WIN, lim))
    return st["s"]


def settle(n, timeout=6.0, win=0.35, tol=0.006, guard=True):
    t0 = time.time(); buf = []
    while True:
        sample(guard)
        a = ax(n)
        buf.append((time.time(), pos(a), tau(a)))
        buf = [x for x in buf if x[0] >= time.time() - win]
        span = max(x[1] for x in buf) - min(x[1] for x in buf)
        cmd_ok = a.get("p_cmd") is not None and abs(a["p_cmd"] - a["p_target"]) < 1e-3
        if time.time() - t0 > win + 0.15 and span < tol and cmd_ok:
            return (sum(x[1] for x in buf) / len(buf), sum(x[2] for x in buf) / len(buf))
        if time.time() - t0 > timeout:
            raise Abort("軸%d が %.0f s 待っても止まらない（揺れ %.4f rad）" % (n, timeout, span))


def hit(n, j, p_from, v, thr, limit=None, back=BACK_FAST, skip=0.0, vslow=0.0, ema=EMA_FAST, wait=0.5):
    S = j["S"]; travel = rad(j["travel"])
    dist = travel if limit is None else limit + 0.3
    t0 = time.time()
    post("set", node=n, stop_dir=S, stop_iq=thr, stop_skip=skip, stop_vslow=vslow, stop_ema_s=ema, glide=v, p=p_from + S * dist)
    while True:
        sample()
        a = ax(n)
        h = a.get("stop_hit")
        if h and h.get("t", 0) >= t0:
            time.sleep(wait)
            h2 = ax(n).get("stop_hit")
            if h2 and h2.get("t") == h.get("t"):
                h = h2
            go(n, h["pos"] - S * back, V_PROBE)
            return h["pos"], h
        moved = S * (pos(a) - p_from)
        if limit is not None and moved > limit:
            post("set", node=n, stop_iq=0)
            post("here", node=n)
            return None
        if moved > travel - 0.3:
            post("set", node=n, stop_iq=0)
            hold_here("軸%d（%s）が %.0f° 回っても当たらない" % (n, j["name"], j["travel"]))
        if time.time() - t0 > dist / v + 10:
            post("set", node=n, stop_iq=0)
            hold_here("軸%d 当てる途中で時間切れ" % n)


def fit(pts):
    m = len(pts)
    mf = sum(f for f, _ in pts) / m; mp = sum(p for _, p in pts) / m
    sff = sum((f - mf) ** 2 for f, _ in pts)
    c = sum((f - mf) * (p - mp) for f, p in pts) / sff
    p0 = mp - c * mf
    res = (sum((p - (p0 + c * f)) ** 2 for f, p in pts) / m) ** 0.5
    return p0, c, res


def fast_hit(n, j, p_from, skip=None, quick=False):
    p_hit, h = hit(n, j, p_from, j["v"], j["thr"], skip=rad(j["skip"]) if skip is None else skip, vslow=VSLOW,
                   back=(0.05 if quick else BACK_FAST), wait=(0.15 if quick else 0.5))
    if not quick:
        settle(n)
    print("  速く当たった（出力 %.0f°/s）: 出力 %.3f°・電流の最大 %.2f A・一番奥 出力 %.3f°"
          % (deg(j["v"]), deg(p_hit), h.get("peak", 0), deg(h.get("reach", p_hit))))
    return p_hit, h


def detail_once(n, j, p_from, skip=None):
    S = j["S"]
    p_start = p_from
    while True:
        p_hit, h = fast_hit(n, j, p_from, skip=skip)
        pb = pos(ax(n))
        got = hit(n, j, pb, V_SEEK, THR_SEEK, limit=BACK_FAST + SEEK_OVER, back=BACK, ema=EMA_SEEK, skip=0.2)
        if got is not None:
            break
        print("  ゆっくり当て直しても当たらない → 速く当たったのは誤り。そこから続ける")
        p_from = pos(ax(n)); skip = 0.0
        if S * (p_from - p_start) > rad(j["travel"]):
            hold_here("軸%d（%s）が %.0f° 回っても当たらない" % (n, j["name"], j["travel"]))
    p_seek, _ = got
    settle(n)
    p_c = p_seek - S * SEEK_BACK
    pts = []
    for D in D_LIST:
        go(n, p_c - S * BACK, V_PROBE)
        pb, tb = settle(n)
        go(n, p_c + S * D, V_PROBE)
        pk, tk = settle(n)
        f = S * (tk - tb)
        print("    先 %.2f rad: 支える力 %.3f → %.3f N·m・押す力 %.3f N·m・位置 出力 %.3f°" % (D, tb, tk, f, deg(pk)))
        if f >= F_MIN:
            pts.append((f, pk))
        if f > F_MAX:
            break
    go(n, p_c - S * BACK, V_PROBE)
    settle(n)
    if len(pts) < 3:
        hold_here("軸%d 押せた点が %d しかない（3 つ要る）" % (n, len(pts)))
    p0, c, res = fit(pts)
    if S * c <= 0:
        hold_here("軸%d 押すほどストッパから離れる向きに出た" % n)
    off = p0 - p_hit
    print("  ゆっくり当たった 出力 %.3f°・外挿したストッパ 出力 %.3f°（柔らかさ %.3f・外れ %.3f°・%d 点）・オフセット %+.3f°"
          % (deg(p_seek), deg(p0), abs(c), deg(res), len(pts), deg(off)))
    return dict(p_hit=p_hit, p0=p0, off=off, compliance=abs(c), residual=res, peak=h.get("peak"), reach=h.get("reach"))


def finish_joint(n, j, p0):
    S = j["S"]
    if n == 3:
        tgt, what = p0 - S * KNEE_CLOSE_BACK, "閉じたまま持つ"
    elif n == 1:
        tgt, what = p0 - S * rad(j["half"]), "ボディ 0° で持つ"
    else:
        tgt, what = REST[n], "通電前の位置へ"
    vj = max(V_MOVE, j["v"])
    go(n, tgt, vj)
    pm, tm = settle(n, timeout=abs(tgt - pos(ax(n))) / vj + 8)
    print("  %s: 出力 %.3f°・支える力 %.3f N·m" % (what, deg(pm), tm))


def run_detail():
    offs = load(OFFSETS)
    cals = load(CALS)
    for n in ORDER:
        j = JOINTS[n]; S = j["S"]
        print("== %s（軸%d）詳細 %d 回（速く当てる 出力 %.0f°/s・しきい %.1f A）" % (j["name"], n, REP, deg(j["v"]), j["thr"]))
        rs = []
        p_from = pos(ax(n))
        for k in range(REP):
            r = detail_once(n, j, p_from, skip=(None if k == 0 else rad(SPEED_FROM - 12.0)))
            rs.append(r)
            p_from = r["p0"] - S * rad(SPEED_FROM)
            go(n, p_from, V_MOVE); settle(n, timeout=10)
        p0s = [x["p0"] for x in rs]
        good = [x["off"] for x in rs if (x.get("peak") or 0) <= PEAK_OK] or [x["off"] for x in rs]
        good.sort()
        mo = good[len(good) // 2] if len(good) % 2 else 0.5 * (good[len(good) // 2 - 1] + good[len(good) // 2])
        so = (sum((x - mo) ** 2 for x in good) / len(good)) ** 0.5
        print("  → オフセット 中央値 %+.3f°（電流 %.1f A 以下の %d/%d 回）・ばらつき %.3f°・外挿したストッパの幅 %.3f°"
              % (deg(mo), PEAK_OK, len(good), len(rs), deg(so), deg(max(p0s) - min(p0s))))
        dist = S * (sum(p0s) / len(p0s) - REST[n])
        offs[okey(n, j)] = dict(off=mo, std=so, n=len(rs), v=j["v"], thr=j["thr"], dist=dist, when=time.strftime("%Y-%m-%d %H:%M:%S"))
        cals[str(n)] = dict(p0=p0s[-1], mid=p0s[-1] - S * rad(j["half"]), mode="detail", when=time.strftime("%Y-%m-%d %H:%M:%S"))
        CAL_NOW[n] = p0s[-1]
        finish_joint(n, j, p0s[-1])
    cals["session"] = session_now()
    save(OFFSETS, offs); save(CALS, cals)
    print("== ~/joint_offsets.json・~/joint_cal.json に残した")


def run_normal():
    offs = load(OFFSETS)
    cals = load(CALS)
    for n in ORDER:
        j = JOINTS[n]
        o = offs.get(okey(n, j))
        if o is None:
            cand = [v for k, v in offs.items() if k.startswith("%d@" % n)]
            if cand:
                o = min(cand, key=lambda x: abs(x["v"] - j["v"]))
                print("  ⚠ 出力 %.0f°/s のオフセットが無いので、一番近い 出力 %.0f°/s のもの（%+.3f°）で動かす（ストッパの位置はおおよそ）"
                      % (deg(j["v"]), deg(o["v"]), deg(o["off"])))
        if not o or abs(o.get("thr", -1) - j["thr"]) > 1e-6:
            hold_here("軸%d のオフセットが無いか、速さ・しきいが違う（詳細キャリブレーションを先に：legcal.py detail）" % n)
        print("== %s（軸%d）通常（出力 %.0f°/s・オフセット %+.3f°）" % (j["name"], n, deg(j["v"]), deg(o["off"])))
        p_from = pos(ax(n)); skip = rad(NEAR_SKIP); retry = 0
        p_start = p_from
        while True:
            p_hit, h = fast_hit(n, j, p_from, quick=True, skip=skip)
            if (h.get("peak") or 0) > PEAK_OK and retry < 2:
                retry += 1
                print("  電流 %.2f A（%.1f A 超）で強く当たりすぎ → 15° 戻して当て直す（%d 回目）" % (h["peak"], PEAK_OK, retry))
                p_from = p_hit - j["S"] * rad(15.0)
                go(n, p_from, j["v"]); settle(n, timeout=10)
                skip = rad(3.0)
                continue
            dist = o.get("dist")
            early = None if dist is None else dist - j["S"] * (p_hit - REST[n])
            near = j["S"] * (p_hit - p_start) < rad(j["skip"])
            if not near and (early is None or early < rad(DIST_EARLY)):
                break
            if near:
                print("  動き出して %.1f° で当たった（%.0f° までは揺れの誤りと区別できない）→ 戻してゆっくり当て直して確かめる"
                      % (deg(j["S"] * (p_hit - p_start)), j["skip"]))
            else:
                print("  ストッパまでの距離より %.1f° 手前で当たった → 戻してゆっくり当て直して確かめる" % deg(early))
            go(n, p_hit - j["S"] * BACK_FAST, V_PROBE); settle(n, timeout=10)
            pb = pos(ax(n))
            got = hit(n, j, pb, V_SEEK, THR_SEEK, limit=BACK_FAST + SEEK_OVER, back=BACK, ema=EMA_SEEK, skip=0.2)
            if got is not None:
                print("  ゆっくりでも 出力 %.3f° で当たった → 本物のストッパ（速く当たった位置を使う）" % deg(got[0]))
                break
            print("  ゆっくりでは当たらない → 誤りの当たりとして続ける")
            p_from = pos(ax(n)); skip = 0.0
            if j["S"] * (p_from - REST[n]) > rad(j["travel"]):
                hold_here("軸%d（%s）が %.0f° 回っても当たらない" % (n, j["name"], j["travel"]))
        p0 = p_hit + o["off"]
        print("  ストッパ 出力 %.3f°" % deg(p0))
        cals[str(n)] = dict(p0=p0, mid=p0 - j["S"] * rad(j["half"]), mode="normal", when=time.strftime("%Y-%m-%d %H:%M:%S"))
        CAL_NOW[n] = p0
        if n == ORDER[-1] and POSE_ON:
            print("  そのまま基本姿勢へ")
        else:
            finish_joint(n, j, p0)
    cals["session"] = session_now()
    save(CALS, cals)
    print("== ~/joint_cal.json に残した")


def move_all(tg, guard=True, body_stop=False, what=""):
    nodes = [n for n in tg if n in ARMED]
    p_now = {n: pos(ax(n)) for n in nodes}
    d = {n: abs(tg[n] - p_now[n]) for n in nodes}
    dm = max(d.values()) if d else 0.0
    t0 = time.time()
    for n in nodes:
        vn = MOVE_V if dm < 1e-6 else max(MOVE_V_MIN, MOVE_V * d[n] / dm)
        if n == 1 and body_stop and d[n] > 1e-3:
            post("set", node=n, stop_dir=(1.0 if tg[n] > p_now[n] else -1.0), stop_iq=POSE_BODY_THR, stop_skip=0.0,
                 stop_vslow=0.0, stop_ema_s=EMA_FAST, glide=vn, p=tg[n])
        else:
            post("set", node=n, glide=vn, p=tg[n])
    t_end = t0 + dm / MOVE_V + 10
    try:
        while True:
            sample(guard)
            if body_stop and 1 in nodes:
                h = ax(1).get("stop_hit")
                if h and h.get("t", 0) >= t0:
                    hold_here("%sボディが途中で何かに当たった（台の柱？）。その場で持った" % what)
            if all(ax(n).get("p_cmd") is not None and abs(ax(n)["p_cmd"] - tg[n]) < 1e-3 for n in nodes):
                break
            if time.time() > t_end:
                hold_here("%s時間内に着かない" % what)
    finally:
        if body_stop and 1 in nodes:
            try:
                post("set", node=1, stop_iq=0)
            except Exception:
                pass
    return {n: settle(n, timeout=8, guard=guard) for n in nodes}


def joints_now(cals):
    return {n: POSE_STOP[n] + deg(pos(ax(n)) - cals[str(n)]["p0"]) for n in ORDER}


def path_move(cals, j_to, down_first=False, guard=True, what=""):
    j0 = joints_now(cals)
    try:
        p0 = legff.fk(j0[1], j0[2], legff.tout_of(j0[3]))
        p1 = legff.fk(j_to[1], j_to[2], legff.tout_of(j_to[3]))
    except ValueError as e:
        print("  足先の道が組めない（%s）→ 関節をまっすぐ結ぶ" % e)
        return False
    corner = (p0[0], p0[1], p1[2]) if not down_first else (p1[0], p1[1], p0[2])
    segs = [(p0, corner), (corner, p1)]
    lens = [math.dist(a, b) for a, b in segs]
    Ts = [max(0.8, L / FOOT_V) if L > 0.5 else 0.0 for L in lens]
    tot = sum(Ts)
    if tot < 0.05:
        return True
    if tot > FOOT_T_MAX:
        Ts = [T * FOOT_T_MAX / tot for T in Ts]; tot = FOOT_T_MAX
    mj = lambda u: 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
    n_fwd = max(8, int(round(tot / FOOT_DT)))
    fwd = []
    for k in range(n_fwd + 1):
        t = tot * k / n_fwd
        if Ts[0] > 0 and t <= Ts[0]:
            a, b = segs[0]; u = mj(t / Ts[0])
        else:
            a, b = segs[1]; u = mj(min(1.0, (t - Ts[0]) / Ts[1])) if Ts[1] > 0 else 1.0
        pf = tuple(a[i] + (b[i] - a[i]) * u for i in range(3))
        try:
            body, hip, _tout, tin = legff.ik(pf)
        except ValueError as e:
            print("  足先の道が組めない（%s）→ 関節をまっすぐ結ぶ" % e)
            return False
        ang = {1: body, 2: hip, 3: tin}
        fwd.append([cals[str(n)]["p0"] + rad(ang[n] - POSE_STOP[n]) for n in (1, 2, 3)])
    pts = fwd + fwd[-2:0:-1]
    T = 2.0 * tot
    print("  %s足先の道：%s（%.1f s）: 前後 %+.0f・横 %+.0f・下 %.0f mm → 前後 %+.0f・横 %+.0f・下 %.0f mm" % (
        what, "寄せる → 上下" if down_first else "上下 → 寄せる", tot, p0[0], p0[1], -p0[2], p1[0], p1[1], -p1[2]))
    r = post("jtraj", nodes=[1, 2, 3], points=pts, period=T, speed=1.0, name="%s足先の道" % what)
    to = [fwd[-1][k] for k in range(3)]
    t_end = time.time() + T + 10
    stopped = False
    seen = False
    try:
        while time.time() < t_end:
            sample(guard)
            jt = st["s"].get("jt") or {}
            if not jt:
                if not seen:
                    continue
                if not stopped:
                    hold_here("%s足先の道の再生が、着く前にほかの操作で止まった。その場で持った" % what)
                break
            seen = True
            if not stopped and jt.get("stage") == "run" and jt.get("speed"):
                sp, ph = jt["speed"], jt["phase"]
                ph_stop = 0.5 - 0.5 * sp * sp / JT_SPEED_RATE / T
                if ph >= ph_stop - 0.002 and ph < 0.75:
                    post("jtraj_stop", to=to)
                    stopped = True
        else:
            hold_here("%s足先の道の途中で時間切れ" % what)
    except Abort:
        raise
    return True


def go_pose(cals, order=POSE_ORDER):
    tg = {}
    for n in order:
        c = cals.get(str(n))
        if not c:
            hold_here("軸%d のストッパが分からない（基本姿勢へ行けない）" % n)
        tg[n] = c["p0"] + rad(POSE[n] - POSE_STOP[n])
    print("== 基本姿勢へ（立つ高さ 400 mm・ボディ 0°・足先は脚の面の真下）: 膝 Θin %.1f°・ボディ %+.1f°・股 %+.1f°" % (POSE[3], POSE[1], POSE[2]))
    if MODE == "ref" and path_move(cals, dict(POSE), what="立ち上がり："):
        got = {n: settle(n, timeout=8) for n in order}
    else:
        got = move_all(tg, body_stop=True, what="基本姿勢へ行く途中で ")
    for n in order:
        pm, tm = got[n]
        print("  %s: %+.2f°・支える力 %.3f N·m" % (JOINTS[n]["name"], POSE_STOP[n] + deg(pm - cals[str(n)]["p0"]), tm))
    pr = enc_pairs(order)
    cj = load(CALS)
    ses = cj.get("session") or session_now()
    ses["pair"] = {str(n): [pr[n][0], pr[n][1]] for n in order if pr[n][1] is not None}
    cj["session"] = ses
    save(CALS, cj)
    print("== 基本姿勢で持つ（画面の「下ろして切る」で、通電前の姿勢へ戻してから切る）")
    while True:
        sample(limit=I_HOLD)


def wrapc(d):
    return int((d + ENC_N // 2) % ENC_N) - ENC_N // 2


def enc_raw_read(n, secs=0.8):
    vals = []
    last = None
    t_end = time.time() + secs
    while time.time() < t_end:
        sample(guard=False)
        v = (ax(n).get("board") or {}).get("enc_raw")
        if v is not None and v != last:
            vals.append(v)
            last = v
    if not vals:
        return None
    c = sum(math.cos(2 * math.pi * v / ENC_N) for v in vals)
    s_ = sum(math.sin(2 * math.pi * v / ENC_N) for v in vals)
    return (math.atan2(s_, c) / (2 * math.pi) * ENC_N) % ENC_N


def enc_pairs(nodes, secs=0.8):
    ps = {n: [] for n in nodes}
    vs = {n: [] for n in nodes}
    last = {}
    t_end = time.time() + secs
    while time.time() < t_end:
        sample(guard=False)
        for n in nodes:
            a = ax(n)
            if a.get("pos") is not None:
                ps[n].append(pos(a))
            v = (a.get("board") or {}).get("enc_raw")
            if v is not None and v != last.get(n):
                vs[n].append(v)
                last[n] = v
    out = {}
    for n in nodes:
        if not ps[n] or not vs[n]:
            out[n] = (None, None, None)
            continue
        c = sum(math.cos(2 * math.pi * v / ENC_N) for v in vs[n])
        s_ = sum(math.sin(2 * math.pi * v / ENC_N) for v in vs[n])
        out[n] = (sum(ps[n]) / len(ps[n]), (math.atan2(s_, c) / (2 * math.pi) * ENC_N) % ENC_N, max(ps[n]) - min(ps[n]))
    return out


def session_now():
    try:
        t = get("/api/temps")
    except Exception as e:
        print("  サーバの起動時刻が読めない（%s）。この回のキャリブレーションは起動時姿勢の記録に使えない" % e)
        t = {"t_start": None}
    now = time.time()
    boot = {}
    for n in ORDER:
        up = (ax(n).get("board") or {}).get("uptime_s")
        if up is not None:
            boot[str(n)] = now - up
    return dict(srv=None if t.get("t_start") is None else now + t["t_start"], boot=boot, when=time.strftime("%Y-%m-%d %H:%M:%S"))


def run_saveref():
    for n in ORDER:
        a = ax(n)
        if not a.get("alive"):
            raise Refuse("軸%d の返事が無い" % n)
    cals = load(CALS)
    joints, pr = session_joints(cals)
    ref = {}
    for n in ORDER:
        ref[str(n)] = dict(joint=joints[n], raw=pr[n][1], sign=ENC_SIGN, when=time.strftime("%Y-%m-%d %H:%M:%S"))
    save(REF, ref)
    print("== 起動時姿勢を ~/joint_ref.json に残した: " + "・".join(
        "%s %+.1f°" % (JOINTS[n]["name"] + ("（Θin）" if n == 3 else ""), ref[str(n)]["joint"]) for n in ORDER))


def boot_gap(b0, b1):
    d = (b1 - b0) % UPTIME_WRAP
    return min(d, UPTIME_WRAP - d)


def session_joints(cals):
    ses = cals.get("session")
    first = "キャリブレーションを先にしてください"
    if not ses or not all(str(n) in cals for n in ORDER):
        raise Refuse("この電源の区間でキャリブレーションがされていない。" + first)
    now = session_now()
    if now["srv"] is None or ses.get("srv") is None or abs(now["srv"] - ses["srv"]) > SES_TOL_SRV:
        raise Refuse("サーバを立ち上げ直したあと、キャリブレーションがされていない（位置の 0 が変わった）。" + first)
    for n in ORDER:
        b0, b1 = (ses.get("boot") or {}).get(str(n)), now["boot"].get(str(n))
        if b0 is None or b1 is None or boot_gap(b0, b1) > SES_TOL_BOOT:
            raise Refuse("%s（軸%d）の基板が起動し直したあと、キャリブレーションがされていない。" % (JOINTS[n]["name"], n) + first)
    pr = enc_pairs(ORDER)
    for n in ORDER:
        p, r, span = pr[n]
        if p is None or r is None:
            raise Refuse("%s（軸%d）の位置かエンコーダの角度が読めない" % (JOINTS[n]["name"], n))
        if span > STILL_TOL:
            raise Refuse("%s が動いている（0.8 s で %.2f°）。止めてから押してください" % (JOINTS[n]["name"], deg(span)))
        pair = (ses.get("pair") or {}).get(str(n))
        if pair:
            dp = p - pair[0]
            de = ENC_SIGN * wrapc(r - pair[1]) * 2 * math.pi / ENC_N
            res = (dp - de + math.pi) % (2 * math.pi) - math.pi
            if abs(res) > PAIR_TOL:
                raise Refuse("%s（軸%d）の原点がキャリブレーションのあとで付け替わっている（食い違い %.2f°）。" % (JOINTS[n]["name"], n, deg(res)) + first)
    return {n: POSE_STOP[n] + deg(pr[n][0] - cals[str(n)]["p0"]) for n in ORDER}, pr


def run_ref():
    ref = load(REF)
    if not all(str(n) in ref for n in ORDER):
        hold_here("起動時姿勢が記録されていない（「この姿勢を起動時姿勢にする」を先に）")
    cals = load(CALS)
    bad = []
    got = {}
    for n in ORDER:
        r = ref[str(n)]
        raw = enc_raw_read(n)
        if raw is None:
            hold_here("軸%d のエンコーダの角度が読めない（サーバが古い？ krcgui の enc_raw）" % n)
        dc = wrapc(raw - r["raw"])
        dj = math.degrees(r["sign"] * dc * 2 * math.pi / ENC_N) / RATIO
        got[n] = dj
        if abs(dj) > REF_TOL:
            bad.append("%s %+.1f°" % (JOINTS[n]["name"], dj))
    if bad:
        hold_here("起動時姿勢から ずれすぎ（%s・±%.0f° まで）。脚を置き直すか、キャリブレーションで" % ("・".join(bad), REF_TOL))
    for n in ORDER:
        j = JOINTS[n]
        joint_now = ref[str(n)]["joint"] + got[n]
        p0 = REST[n] - rad(joint_now - POSE_STOP[n])
        cals[str(n)] = dict(p0=p0, mid=p0 - j["S"] * rad(j["half"]), mode="ref", when=time.strftime("%Y-%m-%d %H:%M:%S"))
        CAL_NOW[n] = p0
        print("  %s: 起動時姿勢との差 %+.2f° → いま %+.2f°" % (j["name"] + ("（Θin）" if n == 3 else ""), got[n], joint_now))
    cals["session"] = session_now()
    save(CALS, cals)
    print("== ~/joint_cal.json に残した（起動時姿勢から・当てずに）")


def run_speed():
    spd = load(SPEEDS)
    only = [int(x) for x in os.environ.get("LEGCAL_ONLY", "").split(",") if x]
    for n in ORDER:
        j = JOINTS[n]; S = j["S"]
        j0 = dict(j, v=3.0, thr=1.0)
        if only and n not in only:
            print("== %s（軸%d）速さは探さない（形を作るだけ・出力 19°/s）" % (j["name"], n))
            r = detail_once(n, j0, pos(ax(n)))
            finish_joint(n, j, r["p0"])
            continue
        print("== %s（軸%d）まずストッパを知る（出力 19°/s）" % (j["name"], n))
        r = detail_once(n, j0, pos(ax(n)))
        p0 = r["p0"]
        best = None; table = []
        for v in SPEED_LIST:
            ok = True; peaks = []; hits = []
            for k in range(SPEED_HITS):
                p_from = p0 - S * rad(SPEED_FROM)
                go(n, p_from, V_MOVE); settle(n, timeout=10)
                got = hit(n, j, p_from, v, j["thr"], limit=rad(SPEED_FROM + 10.0), skip=rad(SPEED_FROM - 12.0), vslow=VSLOW)
                if got is None:
                    print("  出力 %.0f°/s: 当たらない" % deg(v)); ok = False; break
                p_hit, h = got
                settle(n)
                peaks.append(h.get("peak", 0)); hits.append(p_hit)
                early = S * (p0 - p_hit)
                if early > rad(EARLY_LIMIT):
                    print("  出力 %.0f°/s: ストッパの %.1f° 手前で当たったと言った（誤り）" % (deg(v), deg(early))); ok = False; break
                if h.get("peak", 0) > PEAK_LIMIT:
                    ok = False
            if hits:
                sp = max(hits) - min(hits)
                row = dict(v=v, peak=max(peaks), spread=sp, mean_off=(p0 - sum(hits) / len(hits)))
                table.append(row)
                print("  出力 %5.0f°/s: 電流の最大 %.2f A・当たった位置の幅 %.3f°・外挿ストッパとの差 %+.3f°%s"
                      % (deg(v), max(peaks), deg(sp), deg(row["mean_off"]), "" if ok else "  ← 超えた"))
            if not ok:
                break
            best = v
        use = None if best is None else best * SPEED_MARGIN
        print("  → 通った一番速い 出力 %s°/s・使う速さ 出力 %s°/s" % ("—" if best is None else "%.0f" % deg(best),
                                                            "—" if use is None else "%.0f" % deg(use)))
        spd[str(n)] = dict(best=best, use=use, peak_limit=PEAK_LIMIT, table=table, when=time.strftime("%Y-%m-%d %H:%M:%S"))
        save(SPEEDS, spd)
        finish_joint(n, j, p0)


def back_targets():
    if not TO_REF[0]:
        return dict(REST)
    ref = load(REF)
    if all(str(n) in ref for n in ORDER) and all(n in CAL_NOW for n in ORDER):
        print("== 起動時姿勢へ戻して切る: " + "・".join(
            "%s %+.1f°" % (JOINTS[n]["name"] + ("（Θin）" if n == 3 else ""), ref[str(n)]["joint"]) for n in ORDER))
        return {n: CAL_NOW[n] + rad(ref[str(n)]["joint"] - POSE_STOP[n]) for n in ORDER}
    print("!! 起動時姿勢の記録か、この回の原点が無い → 通電前の位置へ戻す")
    return dict(REST)


def return_and_off(order):
    RETURNING[0] = True
    TGT = back_targets()
    for n in ARMED:
        try:
            post("set", node=n, stop_iq=0)
            post("here", node=n)
        except Exception:
            pass
    time.sleep(0.3)
    tgt = {n: TGT[n] for n in order if n in ARMED and n in TGT}
    print("  3 関節いっしょに%s: " % ("起動時姿勢へ" if TO_REF[0] else "通電前の位置へ") + "・".join(
        "%s 出力 %.2f° → %.2f°" % (JOINTS[n]["name"], deg(pos(ax(n))), deg(tgt[n])) for n in tgt))
    try:
        cal_now = {str(n): {"p0": CAL_NOW[n]} for n in CAL_NOW}
        j_to = {n: POSE_STOP[n] + deg(tgt[n] - CAL_NOW[n]) for n in tgt} if all(n in CAL_NOW for n in tgt) and len(tgt) == 3 else None
        if not (j_to and path_move(cal_now, j_to, down_first=True, guard=False, what="戻す：")):
            move_all(tgt, guard=False)
        else:
            for n in tgt:
                settle(n, timeout=8, guard=False)
    except Abort as e:
        print("!! 止まり切らない（%s）" % e)
    for n in order:
        if n not in ARMED:
            continue
        buf = []
        for _ in range(5):
            sample(guard=False); buf.append(tau(ax(n)))
        tq = sum(buf) / len(buf)
        if abs(tq) >= REST_TAU:
            g = -1.0 if tq > 0 else 1.0
            print("   軸%d まだ %.3f N·m 支えている → 重さの向きへ下ろす" % (n, tq))
            go(n, pos(ax(n)) + g * REST_MORE, V_PROBE)
            buf = []
            t_end = time.time() + REST_MORE / V_PROBE + 3
            while time.time() < t_end:
                sample(guard=False)
                buf = (buf + [tau(ax(n))])[-10:]
                if len(buf) >= 10 and abs(sum(buf) / len(buf)) < REST_TAU / 2:
                    break
            post("here", node=n)
            time.sleep(0.5)
        print("   軸%d 支える力 %.3f N·m で切る" % (n, tau(ax(n))))
    post("disarm")
    del ARMED[:]
    print("  通電を切った（全軸）")


def main():
    spd = load(SPEEDS)
    for n in ORDER:
        u = (spd.get(str(n)) or {}).get("use")
        if u and MODE != "speed":
            JOINTS[n]["v"] = round(u * SCALE, 4)
    threading.Thread(target=hb, daemon=True).start()
    time.sleep(0.6)
    for n in ORDER:
        a = ax(n)
        if not a["alive"] or a["tripped"] or a.get("arm_block"):
            raise SystemExit("軸%d を始められない（返事なし・遮断中・%s）" % (n, a.get("arm_block")))
    if st["s"]["armed"]:
        raise SystemExit("もう通電中")
    for n in ORDER:
        post("set", node=n, kp=KP, kd=KD, glide=V_SLOW, stop_iq=0)
    for k in range(3):
        post("arm", cid=CID)
        time.sleep(0.4)
        if all(ax(n).get("armed") for n in ORDER):
            break
        print("  通電が断られた（%s）。%d 回目" % (st["s"].get("note"), k + 1))
        try:
            post("disarm")
        except Abort:
            pass
        time.sleep(1.0)
    else:
        raise Abort("通電できなかった")
    ARMED.extend(ORDER)
    for n in ORDER:
        post("mode", node=n, mode="hold")
    time.sleep(0.3)
    for n in ORDER:
        if ax(n).get("mode") != "hold":
            raise Abort("軸%d が位置保持に入れない: %s" % (n, st["s"].get("note")))
        REST[n] = pos(ax(n))
    print("%s: " % MODE + "・".join("%s 出力 %.2f°（当てる %.0f°/s）" % (JOINTS[n]["name"], deg(REST[n]), deg(JOINTS[n]["v"])) for n in ORDER))
    {"normal": run_normal, "detail": run_detail, "speed": run_speed, "ref": run_ref}[MODE]()
    if MODE in ("normal", "ref") and POSE_ON:
        go_pose(load(CALS), order=POSE_ORDER_REF if MODE == "ref" else POSE_ORDER)


def hold_wait(here=False):
    try:
        try:
            if here:
                for n in ARMED:
                    try:
                        post("here", node=n)
                    except Exception as e:
                        print("  軸%d を止める指令が送れない %s" % (n, e))
            print("== その場で持つ（画面の「下ろして切る」で、戻してから切る）")
            bad_since = None
            while True:
                try:
                    sample(guard=False)
                    bad_since = None
                except (Abort, Stop):
                    raise
                except Exception as e:
                    now = time.time()
                    if bad_since is None:
                        bad_since = now
                        print("  状態の形が読めない（%s: %s）。持ったまま読み直す" % (type(e).__name__, e))
                    elif now - bad_since > 0.6:
                        print("!! 非常停止: 状態が 0.6 s 読めない")
                        try:
                            post("estop")
                        except Exception:
                            pass
                        raise Stop("状態が読めない")
                    time.sleep(0.05)
        except UserStop as e2:
            RETURNING[0] = True
            print("== 止める（%s）" % e2)
            print("== 戻して切る")
            return_and_off((2, 3, 1))
    except (Abort, Stop) as e3:
        print("!! 戻せなかった:", e3)


def main_saveref():
    threading.Thread(target=hb, daemon=True).start()
    time.sleep(0.6)
    if st["s"] is None:
        raise Refuse("サーバの状態が読めない")
    run_saveref()


if __name__ == "__main__" and MODE == "saveref":
    try:
        main_saveref()
    except Refuse as e:
        print("!! できません: %s" % e)
        stop = True
        time.sleep(0.2)
        sys.exit(1)
    stop = True
    time.sleep(0.2)
    sys.exit(0)

def back_by_user(e):
    RETURNING[0] = True
    print("== 止める（%s）" % e)
    print("== 戻して切る")
    try:
        return_and_off((2, 3, 1))
    except (Abort, Stop) as e2:
        print("!! 戻せなかった:", e2)


if __name__ == "__main__":
    t_start = time.time()
    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGUSR1, on_usr1)
    print(USR1_MARK)
    try:
        try:
            try:
                main()
                RETURNING[0] = True
                print("== 戻して切る")
                return_and_off((2, 3, 1))
            except UserStop as e:
                back_by_user(e)
            except Abort as e:
                print("!! やめる:", e)
                if ARMED:
                    hold_wait()
            except Stop as e:
                print("!! 止まった:", e)
            except Exception as e:
                if RETURNING[0]:
                    raise
                print("!! やめる（思わぬ例外 %s: %s）" % (type(e).__name__, e))
                traceback.print_exc(file=sys.stdout)
                if ARMED:
                    hold_wait(here=True)
        except UserStop as e:
            back_by_user(e)
        finally:
            if ARMED:
                print("!! 戻し切れずに通電が残っている。ここで切る（脱力する）")
                try:
                    post("disarm")
                except Exception:
                    pass
            print("かかった時間 %.0f 秒" % (time.time() - t_start))
    finally:
        stop = True
        time.sleep(0.2)
