#!/usr/bin/env python3
import json, math, os, signal, sys, threading, time, urllib.request
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import legff
import legcal

B = "http://127.0.0.1:8790"
CID = "claude-squatlog"
STOP = {3: -48.90, 1: -48.0, 2: -110.0}
L = 250.0
STAGES = [(40.0, 10.0, 2), (70.0, 14.0, 2)]
N_PTS = 200
I_STOP = 5.0
THERM_STOP = 60
ERR_STOP = 3.0
V_MAX = 150.0
A_MAX = 130.0
JT_SPEED_RATE = 1.0
KNEE = [[68, -135.6791], [68.25, -135.3878], [68.5, -135.0971], [68.75, -134.807], [69, -134.5175], [69.25, -134.2285], [69.5, -133.94], [69.75, -133.6521], [70, -133.3647], [70.25, -133.0779], [70.5, -132.7915], [70.75, -132.5057], [71, -132.2203], [71.25, -131.9355], [71.5, -131.6511], [71.75, -131.3672], [72, -131.0837], [72.25, -130.8007], [72.5, -130.5182], [72.75, -130.2361], [73, -129.9544], [73.25, -129.6732], [73.5, -129.3924], [73.75, -129.112], [74, -128.832], [74.25, -128.5524], [74.5, -128.2733], [74.75, -127.9945], [75, -127.7161], [75.25, -127.4381], [75.5, -127.1604], [75.75, -126.8832], [76, -126.6063], [76.25, -126.3298], [76.5, -126.0536], [76.75, -125.7778], [77, -125.5023], [77.25, -125.2272], [77.5, -124.9524], [77.75, -124.678], [78, -124.4039], [78.25, -124.1301], [78.5, -123.8566], [78.75, -123.5835], [79, -123.3106], [79.25, -123.0381], [79.5, -122.7659], [79.75, -122.494], [80, -122.2224], [80.25, -121.9511], [80.5, -121.6801], [80.75, -121.4094], [81, -121.1389], [81.25, -120.8688], [81.5, -120.5989], [81.75, -120.3293], [82, -120.06], [82.25, -119.791], [82.5, -119.5222], [82.75, -119.2537], [83, -118.9855], [83.25, -118.7175], [83.5, -118.4498], [83.75, -118.1823], [84, -117.9151], [84.25, -117.6481], [84.5, -117.3814], [84.75, -117.1149], [85, -116.8487], [85.25, -116.5827], [85.5, -116.317], [85.75, -116.0515], [86, -115.7862], [86.25, -115.5212], [86.5, -115.2564], [86.75, -114.9918], [87, -114.7274], [87.25, -114.4633], [87.5, -114.1994], [87.75, -113.9357], [88, -113.6722], [88.25, -113.409], [88.5, -113.146], [88.75, -112.8831], [89, -112.6205], [89.25, -112.3581], [89.5, -112.0959], [89.75, -111.8339], [90, -111.5722], [90.25, -111.3106], [90.5, -111.0492], [90.75, -110.788], [91, -110.5271], [91.25, -110.2663], [91.5, -110.0057], [91.75, -109.7453], [92, -109.4851], [92.25, -109.2251], [92.5, -108.9653], [92.75, -108.7057], [93, -108.4463], [93.25, -108.187], [93.5, -107.928], [93.75, -107.6691], [94, -107.4104], [94.25, -107.1519], [94.5, -106.8936], [94.75, -106.6355], [95, -106.3775], [95.25, -106.1197], [95.5, -105.8621], [95.75, -105.6047], [96, -105.3475], [96.25, -105.0904], [96.5, -104.8335], [96.75, -104.5768], [97, -104.3202], [97.25, -104.0638], [97.5, -103.8076], [97.75, -103.5516], [98, -103.2957], [98.25, -103.04], [98.5, -102.7845], [98.75, -102.5291], [99, -102.2739], [99.25, -102.0188], [99.5, -101.764], [99.75, -101.5093], [100, -101.2547], [100.25, -101.0003], [100.5, -100.7461], [100.75, -100.4921], [101, -100.2382], [101.25, -99.9844], [101.5, -99.7309], [101.75, -99.4775], [102, -99.2242], [102.25, -98.9711], [102.5, -98.7182], [102.75, -98.4654], [103, -98.2128], [103.25, -97.9603], [103.5, -97.708], [103.75, -97.4559], [104, -97.2039], [104.25, -96.9521], [104.5, -96.7004], [104.75, -96.4489], [105, -96.1975], [105.25, -95.9463], [105.5, -95.6952], [105.75, -95.4443], [106, -95.1936], [106.25, -94.943], [106.5, -94.6925], [106.75, -94.4422], [107, -94.1921], [107.25, -93.9421], [107.5, -93.6923], [107.75, -93.4426], [108, -93.1931], [108.25, -92.9437], [108.5, -92.6945], [108.75, -92.4454], [109, -92.1965], [109.25, -91.9478], [109.5, -91.6992], [109.75, -91.4507], [110, -91.2024], [110.25, -90.9542], [110.5, -90.7062], [110.75, -90.4584], [111, -90.2107], [111.25, -89.9632], [111.5, -89.7158], [111.75, -89.4685], [112, -89.2215], [112.25, -88.9745], [112.5, -88.7278], [112.75, -88.4811], [113, -88.2347], [113.25, -87.9884], [113.5, -87.7422], [113.75, -87.4962], [114, -87.2503], [114.25, -87.0046], [114.5, -86.7591], [114.75, -86.5137], [115, -86.2685], [115.25, -86.0234], [115.5, -85.7785], [115.75, -85.5337], [116, -85.2891], [116.25, -85.0447], [116.5, -84.8004], [116.75, -84.5562], [117, -84.3123], [117.25, -84.0684], [117.5, -83.8248], [117.75, -83.5813], [118, -83.3379], [118.25, -83.0948], [118.5, -82.8517], [118.75, -82.6089], [119, -82.3662], [119.25, -82.1236], [119.5, -81.8813], [119.75, -81.6391], [120, -81.397], [120.25, -81.1551], [120.5, -80.9134], [120.75, -80.6719], [121, -80.4305], [121.25, -80.1893], [121.5, -79.9482], [121.75, -79.7073], [122, -79.4666], [122.25, -79.2261], [122.5, -78.9857], [122.75, -78.7455], [123, -78.5055], [123.25, -78.2656], [123.5, -78.0259], [123.75, -77.7864], [124, -77.5471], [124.25, -77.3079], [124.5, -77.069], [124.75, -76.8301], [125, -76.5915], [125.25, -76.3531], [125.5, -76.1148], [125.75, -75.8767], [126, -75.6388], [126.25, -75.4011], [126.5, -75.1636], [126.75, -74.9262], [127, -74.689], [127.25, -74.452], [127.5, -74.2153], [127.75, -73.9787], [128, -73.7422], [128.25, -73.506], [128.5, -73.27], [128.75, -73.0342], [129, -72.7985], [129.25, -72.5631], [129.5, -72.3278], [129.75, -72.0928], [130, -71.8579], [130.25, -71.6233], [130.5, -71.3888], [130.75, -71.1546], [131, -70.9205], [131.25, -70.6867], [131.5, -70.4531], [131.75, -70.2197], [132, -69.9865], [132.25, -69.7535], [132.5, -69.5207], [132.75, -69.2881], [133, -69.0558], [133.25, -68.8236], [133.5, -68.5917], [133.75, -68.36], [134, -68.1285], [134.25, -67.8973], [134.5, -67.6663], [134.75, -67.4355], [135, -67.2049]]


class Hangup(BaseException):
    pass


HANG = {"got": None, "closing": False}


def on_hangup(signum, frame):
    first = HANG["got"] is None
    if first:
        try:
            HANG["got"] = signal.Signals(signum).name
        except ValueError:
            HANG["got"] = str(signum)
    if first and not HANG["closing"]:
        raise Hangup("合図 %s" % signum)


def say(*a):
    try:
        print(*a, flush=True)
    except Exception:
        pass


def get(p):
    return json.load(urllib.request.urlopen(B + p, timeout=2))


def post(a, **pr):
    req = urllib.request.Request(B + "/api/cmd", data=json.dumps({"action": a, "params": pr}).encode(),
                                 headers={"Content-Type": "application/json"})
    return json.load(urllib.request.urlopen(req, timeout=3))


def tin_of(tout):
    for (a, ta), (b, tb) in zip(KNEE, KNEE[1:]):
        if a <= tout <= b:
            return ta + (tb - ta) * (tout - a) / (b - a)
    raise ValueError("Θout %.2f は表の外" % tout)


def ik(h):
    c = (2 * L * L - h * h) / (2 * L * L)
    gam = math.degrees(math.acos(c))
    tout = 180.0 - gam
    alpha = math.degrees(math.acos(h / (2 * L)))
    return {1: 0.0, 2: -alpha, 3: tin_of(tout)}, tout


def cal_check(cal):
    legcal.MODE = "saveref"
    legcal.CID = CID
    legcal.B = B
    legcal.stop = False
    th = threading.Thread(target=legcal.hb, daemon=True)
    th.start()
    try:
        t_end = time.time() + 2.0
        while legcal.st["s"] is None and time.time() < t_end:
            time.sleep(0.05)
        if legcal.st["s"] is None:
            raise legcal.Refuse("サーバの状態が読めない")
        return legcal.session_joints(cal)[0]
    finally:
        legcal.stop = True
        th.join(timeout=1.0)


def main():
    global STAGES
    opt = dict(x.split("=", 1) for x in sys.argv[1:] if "=" in x)
    FF = opt.get("ff")
    F = float(opt.get("F", "0"))
    if FF not in (None, "none", "leg", "ground") or not (0 <= F <= 80):
        raise SystemExit("ff は none・leg・ground、F は 0〜80 N")
    args = [x for x in sys.argv[1:] if "=" not in x]
    if args:
        STAGES = [tuple(float(v) for v in x.split(":")) for x in args]
        STAGES = [(A, T, int(r)) for A, T, r in STAGES]
        if any(not (0 < A <= A_MAX and 0.8 <= T <= 20 and A * math.pi / T <= V_MAX) for A, T, _r in STAGES):
            raise SystemExit("深さは %.0f mm まで・周期は 0.8〜20 s・足先の速さ（A·π/T）は %.0f mm/s まで" % (A_MAX, V_MAX))
    HOLD = float(opt.get("hold", "0"))
    if HOLD and args:
        raise SystemExit("hold と段は一緒に渡さない")
    if not (0 <= HOLD <= 600):
        raise SystemExit("hold は 600 s まで")
    cal = json.load(open(legcal.CALS))
    mot = lambda n, ang: cal[str(n)]["p0"] + math.radians(ang - STOP[n]) * 9.0
    s = get("/api/state?cid=%s" % CID)
    if not s["armed"] or any(a["mode"] != "hold" for a in s["axes"]):
        raise SystemExit("基本姿勢で持っていない（armed %s）" % s["armed"])
    if s.get("jt"):
        raise SystemExit("軌道をもう再生している")
    base = ik(400.0)[0]
    try:
        now_j = cal_check(cal)
    except legcal.Refuse as e:
        raise SystemExit("!! 動かさない: %s" % e)
    far = ["%s %+.1f°（基本姿勢 %+.1f°）" % (legcal.JOINTS[n]["name"], now_j[n], base[n]) for n in (1, 2, 3) if abs(now_j[n] - base[n]) > ERR_STOP]
    if far:
        raise SystemExit("!! 動かさない: 基本姿勢にいない（%s・±%.0f° まで）。legcal が「== 基本姿勢で持つ」で持っているときだけ走らせる" % ("・".join(far), ERR_STOP))
    out = "/tmp/squat_%s.jsonl" % time.strftime("%Y%m%d_%H%M%S")
    f = open(out, "w")
    f.write(json.dumps(dict(kind="setup", stages=STAGES, n_pts=N_PTS, cal=cal, stop=STOP, ff=FF, F=F,
                            base={str(k): v for k, v in ik(400.0)[0].items()}), ensure_ascii=False) + "\n")
    since = s.get("seq", 0)
    base_m = [mot(n, base[n]) for n in (1, 2, 3)]
    why_stop = None
    playing = [False]
    iq_win = []

    def get_retry(p):
        for k in range(3):
            try:
                return get(p)
            except Exception as e:
                if k == 2:
                    raise
                print("  状態が読めない（%s）。読み直す" % e)

    def log_until(t_end, stage):
        nonlocal since, why_stop
        while time.time() < t_end:
            st = get_retry("/api/state?cid=%s&since=%d" % (CID, since))
            now = time.time()
            rec = dict(kind="st", t=now, stage=stage, jt=(st.get("jt") or {}).get("stage"), axes={})
            last = since
            for a in st["axes"]:
                b = a.get("board") or {}
                rec["axes"][str(a["node"])] = dict(pos=a.get("pos"), p_cmd=a.get("p_cmd"), iq=a.get("iq"), vel=a.get("vel"),
                                                   temp=b.get("temp_c"), therm=b.get("therm_pct"), smp=a.get("samples"))
                last = max(last, a.get("seq_last") or since)
            since = last
            f.write(json.dumps(rec) + "\n")
            k = rec["axes"]["3"]
            iq_win.append((now, abs(k["iq"] or 0)))
            iq_win[:] = [x for x in iq_win if x[0] >= now - 0.3]
            m = sum(x[1] for x in iq_win) / len(iq_win)
            errs = [abs(math.degrees((x["pos"] - x["p_cmd"]) / 9.0)) for x in rec["axes"].values()
                    if x["pos"] is not None and x["p_cmd"] is not None]
            therm = max((x["therm"] or 0) for x in rec["axes"].values())
            if m > I_STOP:
                why_stop = "膝の電流 %.2f A（0.3 s 平均）" % m
            elif therm > THERM_STOP:
                why_stop = "熱の余裕の使用 %d %%" % therm
            elif errs and max(errs) > ERR_STOP:
                why_stop = "目標とのずれ %.1f°" % max(errs)
            if why_stop:
                return False
            time.sleep(0.2)
        return True

    try:
        if HOLD:
            log_until(time.time() + HOLD, "hold%.0f" % HOLD)
            return
        log_until(time.time() + 3.0, "before")
        for A, T, reps in STAGES:
            pts, rows, rr = [], [], []
            for i in range(N_PTS):
                h = 400.0 - A * (1 - math.cos(2 * math.pi * i / N_PTS)) / 2
                ang, tout = ik(h)
                pts.append([mot(n, ang[n]) for n in (1, 2, 3)])
                rows.append((ang[2], tout, ang[3]))
                rr.append(0.5 / (tin_of(tout + 0.25) - tin_of(tout - 0.25)))
            extra = {}
            if FF is not None:
                tg, ti = legff.ff_cycle(rows, rr, T, F if FF == "ground" else 0.0)
                tg = [[0.0, x[1], x[2]] for x in tg]
                k3 = lambda v: [v, v, v]
                extra = dict(tg=tg, ti=ti, sw=[0.0] * N_PTS, kp=k3(12.0), kd=k3(0.15), kp_sw=k3(12.0), kd_sw=k3(0.15),
                             tff_k=(0.0 if FF == "none" else 1.0))
            playing[0] = True
            r = post("jtraj", nodes=[1, 2, 3], points=pts, period=T, speed=1.0,
                     name="屈伸の記録 %.0f mm・%.0f s・前置き %s" % (A, T, FF or "持っているまま"), **extra)
            print("== 屈伸 %.0f mm・周期 %.0f s × %d: %s" % (A, T, reps, r))
            if not r.get("ok"):
                playing[0] = False
                why_stop = "jtraj が断られた: %s" % r.get("err")
                break
            if not log_until(time.time() + T * reps + 1.0, "A%.0f_T%.0f%s" % (A, T, "_" + FF if FF else "")):
                break
            for _k in range(2):
                jt = get_retry("/api/state?cid=%s" % CID).get("jt") or {}
                if not jt or not jt.get("speed"):
                    break
                sp, ph, TT = jt["speed"], jt["phase"], jt["period"]
                ph_stop = (1.0 - 0.5 * sp * sp / JT_SPEED_RATE / TT) % 1.0
                wait = ((ph_stop - ph) % 1.0) * TT / sp
                if wait > 0.5 and _k == 0:
                    if not log_until(time.time() + wait - 0.35, "A%.0f_T%.0f%s" % (A, T, "_" + FF if FF else "")):
                        break
                    continue
                time.sleep(max(0.0, wait))
                break
            if why_stop:
                break
            if post("jtraj_stop", to=base_m).get("ok"):
                playing[0] = False
            print("== 止めて基本姿勢へ")
            t_end = time.time() + 15
            while time.time() < t_end and get_retry("/api/state?cid=%s" % CID).get("jt"):
                log_until(time.time() + 0.5, "stopping")
            log_until(time.time() + 3.0, "rest")
    finally:
        HANG["closing"] = True
        if why_stop or playing[0]:
            why = why_stop or ("ssh が切れた・止めてと頼まれた（%s）" % HANG["got"] if HANG["got"] else "途中で抜けた（例外・中断）")
            err = None
            try:
                post("jtraj_stop", to=base_m)
            except Exception as e:
                err = e
            say("!! 止める: %s → 基本姿勢へ（脱力しない）" % why)
            if err is not None:
                say("!! 止めるが送れない:", err)
            try:
                log_until(time.time() + 4.0, "abort")
            except Exception as e:
                say("  止めたあとの記録が読めない:", e)
        f.close()
        say("== 記録:", out)


if __name__ == "__main__":
    for _nm in ("SIGHUP", "SIGTERM"):
        if hasattr(signal, _nm):
            signal.signal(getattr(signal, _nm), on_hangup)
    try:
        main()
    except Hangup:
        sys.exit(1)
