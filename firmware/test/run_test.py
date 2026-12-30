"""Build and run the PC tests with MSVC (no board, no ESP-IDF):

    seq_test  the inspection sequence and the guard of the jog (components/inspect)
    mb_test   the Modbus link to the IO board: the master of components/panel against the slave
              of stm32/io_board
    result_test  the result file's lines and the scanner input (components/result)
    reslog_test  the watch history in the machine's flash (components/result/result_log.c)
    chart_test the lines of the chart link to the web page on a PC (components/chartlink)
    axis_test the CiA402 axis layer (components/ecat/ecat_axis.c) against its simulated drive
    din_test  the wiring check of the drive inputs (components/ecat/ecat_drive_in.c)
    log_test  seq_test again with the run log (components/inspect/inspect_log.c) following it;
              SEQ_LOG_PRINT=1 prints the log

    python firmware/test/run_test.py

Exit code 0 when every check passes. The builds go to <temp>/phonebtn_test.
"""
import glob
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
COMPS = os.path.join(HERE, "..", "components")
IO_BOARD = os.path.join(HERE, "..", "..", "stm32", "io_board")
BUILD = os.path.join(tempfile.gettempdir(), "phonebtn_test")

INSPECT = os.path.join(COMPS, "inspect")
PANEL = os.path.join(COMPS, "panel")
RESULT = os.path.join(COMPS, "result")
ECAT = os.path.join(COMPS, "ecat")
CHARTLINK = os.path.join(COMPS, "chartlink")
STUBS = os.path.join(HERE, "pc_stubs")
TESTS = [
    ("seq_test", [os.path.join(HERE, "seq_test.c"), os.path.join(INSPECT, "inspect_seq.c"),
                  os.path.join(INSPECT, "inspect_guard.c"),
                  os.path.join(INSPECT, "inspect_recipe.c")],
     [os.path.join(INSPECT, "include")], ["/utf-8"]),
    ("mb_test", [os.path.join(HERE, "mb_test.c"), os.path.join(PANEL, "mb_master.c"),
                 os.path.join(IO_BOARD, "Src", "mb_slave.c")],
     [PANEL, os.path.join(IO_BOARD, "Inc")]),
    ("result_test", [os.path.join(HERE, "result_test.c"), os.path.join(RESULT, "result_csv.c"),
                     os.path.join(INSPECT, "inspect_recipe.c")],
     [os.path.join(RESULT, "include"), os.path.join(INSPECT, "include")]),
    ("reslog_test", [os.path.join(HERE, "reslog_test.c"), os.path.join(RESULT, "result_log.c"),
                     os.path.join(RESULT, "result_csv.c"), os.path.join(INSPECT, "inspect_recipe.c")],
     [os.path.join(RESULT, "include"), os.path.join(INSPECT, "include")]),
    ("chart_test", [os.path.join(HERE, "chart_test.c"), os.path.join(CHARTLINK, "chartlink_fmt.c"),
                    os.path.join(INSPECT, "inspect_recipe.c")],
     [os.path.join(CHARTLINK, "include"), os.path.join(INSPECT, "include")]),
    ("axis_test", [os.path.join(HERE, "axis_test.c"), os.path.join(ECAT, "ecat_axis.c")],
     [STUBS, os.path.join(ECAT, "include")],
     ["/experimental:c11atomics", "/Zc:preprocessor", '/FI"%s"' % os.path.join(STUBS, "axis_compat.h")]),
    ("din_test", [os.path.join(HERE, "din_test.c"), os.path.join(ECAT, "ecat_drive_in.c")],
     [os.path.join(ECAT, "include")]),
    ("log_test", [os.path.join(HERE, "seq_test.c"), os.path.join(INSPECT, "inspect_seq.c"),
                  os.path.join(INSPECT, "inspect_guard.c"),
                  os.path.join(INSPECT, "inspect_recipe.c"), os.path.join(INSPECT, "inspect_log.c"),
                  os.path.join(HERE, "log_stubs.c")],
     [os.path.join(INSPECT, "include"), INSPECT, os.path.join(ECAT, "include"), STUBS],
     ["/utf-8", "/DSEQ_LOG", "/Zc:preprocessor", '/FI"%s"' % os.path.join(STUBS, "log_compat.h")]),
]


def find_vs():
    roots = glob.glob(r"C:\Program Files\Microsoft Visual Studio\*\*") + glob.glob(
        r"C:\Program Files (x86)\Microsoft Visual Studio\*\*")
    for r in sorted(roots, reverse=True):
        cls = glob.glob(os.path.join(r, "VC", "Tools", "MSVC", "*", "bin", "Hostx64", "x64", "cl.exe"))
        devcmd = os.path.join(r, "Common7", "Tools", "VsDevCmd.bat")
        if cls and os.path.isfile(devcmd):
            return devcmd
    sys.exit("Visual Studio with the C++ tools (cl.exe) not found")


def build(devcmd, name, sources, includes, flags=()):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    exe = os.path.join(out, name + ".exe")
    cl = 'cl /nologo /std:c17 /W4 /WX /wd4204 /wd4221 /D_CRT_SECURE_NO_WARNINGS %s %s /Fo"%s\\\\" /Fe"%s" %s' % (
        " ".join(flags), " ".join('/I"%s"' % i for i in includes), out, exe, " ".join('"%s"' % s for s in sources))
    # 2>nul: VsDevCmd prints "'vswhere.exe' is not recognized" on some installs; it still works.
    cmd = 'cmd /c ""%s" -arch=x64 -host_arch=x64 -no_logo 2>nul && %s"' % (devcmd, cl)
    if subprocess.run(cmd, shell=True).returncode != 0:
        sys.exit("%s: build failed" % name)
    return exe


def main():
    devcmd = find_vs()
    failed = 0
    only = sys.argv[1:]
    for name, sources, includes, *flags in TESTS:
        if only and name not in only:
            continue
        exe = build(devcmd, name, sources, includes, flags[0] if flags else ())
        if subprocess.run([exe]).returncode != 0:
            failed += 1
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
