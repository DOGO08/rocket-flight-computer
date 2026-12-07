#!/usr/bin/env python3
"""OpenRocket CSV -> sim_data.h (PROGMEM dizisi).

Kullanim:
    python3 tools/gen_sim_header.py sim/alesta_openrocket.csv firmware/FlightComputer/sim_data.h

OpenRocket'tan su sutunlarla disa aktar (sirayla):
    Time (s), Altitude (m), Altitude above sea level (m), Vertical velocity (m/s),
    Total velocity (m/s), Vertical acceleration (m/s^2), Total acceleration (m/s^2),
    Air pressure (mbar)
"""
import sys

def main(src, dst):
    rows = []
    for line in open(src, encoding="utf-8"):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        p = line.split(",")
        if len(p) != 8:
            continue
        t, alt, _asl, vz, vt, az, _at, pr = (float(x) for x in p)
        rows.append((t, alt, vz, vt, az, pr))
    if len(rows) < 10:
        sys.exit("CSV'de yeterli veri satiri yok")
    with open(dst, "w", encoding="utf-8") as f:
        f.write("// OTOMATIK URETILDI: tools/gen_sim_header.py -- elle duzenleme!\n")
        f.write(f"// Kaynak: {src.split('/')[-1]}  ({len(rows)} satir)\n")
        f.write("#pragma once\n#include \"flight_logic.h\"\n\n")
        f.write("// t[s], irtifa AGL[m], dikey hiz[m/s], toplam hiz[m/s], dikey koordinat ivmesi[m/s^2], basinc[mbar]\n")
        f.write(f"static const int SIM_ROWS = {len(rows)};\n")
        f.write("static const fc::SimRow SIM_DATA[SIM_ROWS] FC_PROGMEM = {\n")
        for r in rows:
            f.write("  {%.4ff,%.3ff,%.3ff,%.3ff,%.3ff,%.3ff},\n" % r)
        f.write("};\n")
    print(f"{len(rows)} satir -> {dst}")

if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
