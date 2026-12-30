"""PC test of the Excel workbook (components/result/result_xlsx.c), needs openpyxl and the WSL of the Lume build:
    python luckfox/test/xlsx_test.py <empty folder> [CSV files of the machine to convert too]
"""
import csv, datetime as dt, os, shutil, subprocess, sys, zipfile
import openpyxl

out = os.path.abspath(sys.argv[1])
here = os.path.dirname(os.path.abspath(__file__))
checks = bad = 0


def check(ok, what):
    global checks, bad
    checks += 1
    bad += not ok
    print("  ok   " if ok else "  FAIL ", what)


def wsl(p):
    p = os.path.abspath(p).replace("\\", "/")
    return "/mnt/" + p[0].lower() + p[2:]


OLD = "Date,Time,QR,Model,Result,P1,P2,Counter"
NEW = OLD + ",P1 Click Rate %,P2 Click Rate %"
A = "2026-12-29,16:17:08,%s,Phone Frame,OK,291.1-121.2-58.4-OK,314.3-150.1-52.2-OK,%d"
files = {
    "mixed": [OLD, A % ("", 1), "12/29/2026,14:40:51,,Phone Frame,NG,300.0-x-x-NG,605.0-1.000-MEAS,2", ",,,,,,,", ",,,,,,,",
              NEW, A % ("", 3) + ",58.4,52.2", ",,,Phone Frame,NG,x-x-x-NG,300.0-x-x-NG,4,x,x"],
    "qr": [NEW] + [A % (q, i) + ",58.4,52.2" for i, q in enumerate(['"A,B""C"', "0012345678901234567890", "<a&b>", "=1+1", "Q" * 126])],
    "points": [NEW, A % ("", 1) + ",58.4,52.2", "Date,Time,QR,Model,Result,P2,Counter,P2 Click Rate %",
               "2026-12-29,16:20:00,,Phone Frame,OK,314.3-150.1-52.2-OK,2,52.2"],
    "cut": [NEW, "2026-12-29,16:1"],
    "long": [NEW] + [A % ("", i) + ",58.4,52.2" for i in range(3000)],
}
for name, lines in files.items():
    with open(os.path.join(out, name + ".csv"), "w", encoding="utf-8", newline="") as f:
        f.write("\r\n".join(lines) + ("" if name == "cut" else "\r\n"))
with open(os.path.join(out, "bytes.csv"), "wb") as f:
    f.write((NEW + "\r\n").encode() + (A % ("@@", 1)).encode().replace(b"@@", b"\xff\x01k\xc3\xa9\xe1\xbb") + b",58.4,52.2\r\n")
with open(os.path.join(out, "other.csv"), "w") as f:
    f.write("a,b\n1,2\n")
real = [shutil.copy(p, out) for p in sys.argv[2:]]
r = subprocess.run(["wsl.exe", "-d", "Ubuntu", "-u", "root", "-e", "bash", wsl(os.path.join(here, "xlsx_test.sh")), wsl(out)],
                   capture_output=True, text=True)
print(r.stdout + r.stderr)
check(r.returncode == 0, "builds without warnings, runs twice, no .tmp left")
check("warning" not in r.stderr, "no warnings")
check("other.csv: Invalid" in r.stdout and "none.csv: No such" in r.stdout, "a file that is not ours, and none, are refused")


def sheet(name):
    p = os.path.join(out, name + ".xlsx")
    check(zipfile.ZipFile(p).testzip() is None, name + ": the zip file is sound")
    return openpyxl.load_workbook(p).active


s = sheet("mixed")
v = [[c.value for c in row] for row in s.iter_rows()]
check(v[0] == NEW.split(",") and len(v) == 5, "one header, the widest, on top; empty lines gone")
check(v[1][0] == dt.datetime(2026, 12, 29) and v[1][1] == dt.time(16, 17, 8), "real date and time")
check(v[1][7:] == [1, 58.4, 52.2], "a line of before gets its click rates out of the points")
check(v[2][0] == "12/29/2026" and v[2][8] == "x" and v[2][9] is None, "a date changed by Excel stays; no click: x; Linear: empty")
check(v[3][7:] == [3, 58.4, 52.2] and v[4][:2] == [None, None] and v[4][8:] == ["x", "x"], "new line; line without a clock")
check(s.freeze_panes == "F2" and s.auto_filter.ref == "A1:J5", "header and result stay in view, filter")
check(all(s.column_dimensions[c].width >= len(str(n)) + 2 for c, n in zip("ABCDEFGHIJ", NEW.split(","))), "columns fit their header")
check(s["E2"].font.color.rgb == "FF0B6A2B" and s["E3"].font.color.rgb == s["F3"].font.color.rgb == "FFB3261E"
      and s["G3"].font.color.rgb == "FF1B1B1B", "OK green, NG red")
s = sheet("qr")
check([s.cell(i, 3).value for i in range(2, 7)] == ['A,B"C', "0012345678901234567890", "<a&b>", "=1+1", "Q" * 126]
      and s["C5"].data_type == "s", "QR codes stay text, with every character")
check(s.freeze_panes == "F2" and s.column_dimensions["C"].width == 60, "a long QR code does not fill the screen")
s = sheet("points")
check([s.cell(i, 1).value for i in (1, 3)] == ["Date", "Date"] and s["H4"].value == 52.2 and s["G4"].value == 2
      and s.auto_filter.ref is None, "other points: a header of their own, no filter")
s = sheet("cut")
check(s["B2"].value == "16:1", "a line cut off by a power failure")
s = sheet("bytes")
check(s["C2"].value == "??ké??", "bad bytes of the scanner cannot spoil the file: " + ascii(s["C2"].value))
s = sheet("long")
check(s.max_row == 3001 and s["H3001"].value == 2999, "3000 lines")
for p in real:
    n = os.path.basename(p)[:-4]
    s = sheet(n)
    lines = [l for l in csv.reader(open(p, encoding="utf-8", newline="")) if any(l) and l[0] != "Date"]
    got = [[c.value for c in row] for row in s.iter_rows(min_row=2)]
    same = len(lines) == len(got)
    for l, g in zip(lines, got):
        same = same and l[4:17] == g[4:17] and int(l[17]) == g[17]
        for i in range(12):
            x = l[5 + i].split("-")[2]
            same = same and g[18 + i] == ("x" if x == "x" else float(x))
    check(same, "%s: %d lines, every value as in the CSV file" % (n, len(lines)))
print("xlsx_test: %d checks, %d failed" % (checks, bad))
sys.exit(bad != 0)
