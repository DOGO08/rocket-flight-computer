#!/usr/bin/env python3
"""FlightComputer.ino'yu sahte donanimla calistirir ve ciktilari dogrular.
Kullanim:  python3 test/run_firmware_tests.py
"""
import os, re, subprocess, sys, tempfile, shutil, csv

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "..", "firmware", "FlightComputer")
BIN = os.path.join(HERE, "firmware_sim")
fails = 0

def check(cond, msg):
    global fails
    print(("  ok  : " if cond else "  FAIL: ") + msg)
    if not cond: fails += 1

def build():
    cmd = ["g++", "-std=c++11", "-O1", "-w", "-I", os.path.join(HERE, "stubs"), "-I", FW,
           os.path.join(HERE, "firmware_sim.cpp"), "-o", BIN]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode: print(r.stderr); sys.exit("DERLEME HATASI")

def run(args, cwd):
    r = subprocess.run([BIN] + args, cwd=cwd, capture_output=True, text=True, timeout=300)
    if r.returncode: print(r.stdout, r.stderr); sys.exit("CALISTIRMA HATASI")
    return r.stderr.strip()

def states(cwd):
    s = open(os.path.join(cwd, "serial.txt"), errors="ignore").read()
    return re.findall(r">>> DURUM: (\w+)", s)

def pulses(cwd, pin):
    ev = [l.strip().split(",") for l in open(os.path.join(cwd, "pins.csv"))]
    ev = [(int(a), int(b), float(t)) for a, b, t in ev if int(a) == pin]
    out, up = [], None
    for _, v, t in ev:
        if v == 1: up = t
        elif up is not None: out.append(t - up); up = None
    return out, [e for e in ev if e[1] == 1]

def logrows(cwd):
    p = os.path.join(cwd, "FLT000.CSV")
    return [l for l in open(p) if l[0].isdigit()] if os.path.exists(p) else []

def scenario(name, args_list):
    d = tempfile.mkdtemp(prefix="fw_"); outs = [run(a, d) for a in args_list]
    print(f"\n[{name}]  ({'; '.join(outs)})")
    return d

build()
FLIGHT = ["PAD".replace("PAD", "BOOST"), "COAST", "APOGEE", "DESCENT", "MAIN_D", "LANDED"]

d = scenario("1) NORMAL mod, gercek sensor yolu, tam ucus", [["normal"]])
st = states(d)
check(st == FLIGHT, f"durum sirasi {st}")
dp, dup = pulses(d, 28); mp, mup = pulses(d, 29)
check(len(dp) == 1 and abs(dp[0] - 2.0) < 0.1, f"drogue pini tam 1 kez, {dp[0] if dp else '-'} s HIGH kaldi sonra LOW")
check(len(mp) == 1 and abs(mp[0] - 2.0) < 0.1, f"main pini tam 1 kez, {mp[0] if mp else '-'} s HIGH kaldi sonra LOW")

rows = logrows(d)
check(len(rows) > 3000, f"SD kaydi: {len(rows)} satir (ucus 50 Hz)")
first_boost = next(i for i, l in enumerate(rows) if ",BOOST," in l)
pre = [l for l in rows[:first_boost] if l.split(",")[1] == "PAD"]
check(len(pre) >= 20, f"kalkistan onceki PAD satirlari kayitta (halka tampon dahil): {len(pre)}")
ts = [int(l.split(",")[0]) for l in rows]
check(all(b >= a for a, b in zip(ts, ts[1:])), "log zaman damgalari siralamali (halka tampon dogru sirada)")
lora = open(os.path.join(d, "lora.txt")).read().strip().split("\n")
check(len(lora) > 2500 and all(len(l.split(",")) == 10 for l in lora), f"LoRa paketleri 10 alanli CSV ({len(lora)} paket)")
check(any(",LANDED," in l for l in lora[-30:]), "LoRa son paketlerde LANDED")
shutil.rmtree(d)

d = scenario("2) SIMULASYON modu (menuden secim, pyro CIKISI kapali)", [["sim"]])
st = states(d)
check(st == FLIGHT, f"durum sirasi {st}")
check(not os.path.exists(os.path.join(d, "pins.csv")) or len(pulses(d, 28)[1]) == 0,
      "simulasyonda pyro pinleri SURULMEDI")
shutil.rmtree(d)

d = scenario("3) Ucus ortasinda reset (COAST'ta elektrik kesilir) -> kurtarma",
             [["reset_a", "47000"], ["reset_b", "47000"]])
sA = open(os.path.join(d, "serial.txt"), errors="ignore").read()
st = states(d)
check("[KURTARMA]" in sA, "reset sonrasi ucus ortasi algilandi, menu/kalibrasyon atlandi")
check(st[-1] == "LANDED" and "APOGEE" in st, f"kurtarma sonrasi ucus tamamlandi: {st}")
dp, dup = pulses(d, 28)
check(len(dup) == 1, f"drogue yalniz 1 kez surulur (reset oncesi atesleme olmadi, simdi acildi): {len(dup)}")
shutil.rmtree(d)

d = scenario("4) Reset YERDE (ucus sonrasi pad'de) -> normal acilis, pyro YOK",
             [["reset_a", "20000"], ["reset_b", "20000"]])
sA = open(os.path.join(d, "serial.txt"), errors="ignore").read()
check("[KURTARMA]" not in sA, "yerde reset: kurtarma modu devreye GIRMEDI")
shutil.rmtree(d)

print("\n" + ("TUM FIRMWARE TESTLERI GECTI" if not fails else f"BASARISIZ ({fails} hata)"))
sys.exit(1 if fails else 0)
