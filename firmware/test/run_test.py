"""Build and run the PC tests with MSVC (no board, no ESP-IDF):

    seq_test  the inspection sequence (components/inspect)
    mb_test   the Modbus link to the IO board: the master of components/panel against the slave
              of stm32/io_board
    result_test  the result file's lines and the scanner input (components/result)

    python firmware/test/run_test.py

Exit code 0 when every check passes. The builds go to <temp>/watchbtn_test.
"""
import glob
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
COMPS = os.path.join(HERE, "..", "components")
IO_BOARD = os.path.join(HERE, "..", "..", "stm32", "io_board")
BUILD = os.path.join(tempfile.gettempdir(), "watchbtn_test")

INSPECT = os.path.join(COMPS, "inspect")
PANEL = os.path.join(COMPS, "panel")
RESULT = os.path.join(COMPS, "result")
TESTS = [
    ("seq_test", [os.path.join(HERE, "seq_test.c"), os.path.join(INSPECT, "inspect_seq.c"),
                  os.path.join(INSPECT, "inspect_recipe.c")],
     [os.path.join(INSPECT, "include")]),
    ("mb_test", [os.path.join(HERE, "mb_test.c"), os.path.join(PANEL, "mb_master.c"),
                 os.path.join(IO_BOARD, "Src", "mb_slave.c")],
     [PANEL, os.path.join(IO_BOARD, "Inc")]),
    ("result_test", [os.path.join(HERE, "result_test.c"), os.path.join(RESULT, "result_csv.c"),
                     os.path.join(INSPECT, "inspect_recipe.c")],
     [os.path.join(RESULT, "include"), os.path.join(INSPECT, "include")]),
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


def build(devcmd, name, sources, includes):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    exe = os.path.join(out, name + ".exe")
    cl = 'cl /nologo /std:c17 /W4 /WX /wd4204 /wd4221 /D_CRT_SECURE_NO_WARNINGS %s /Fo"%s\\\\" /Fe"%s" %s' % (
        " ".join('/I"%s"' % i for i in includes), out, exe, " ".join('"%s"' % s for s in sources))
    # 2>nul: VsDevCmd prints "'vswhere.exe' is not recognized" on some installs; it still works.
    cmd = 'cmd /c ""%s" -arch=x64 -host_arch=x64 -no_logo 2>nul && %s"' % (devcmd, cl)
    if subprocess.run(cmd, shell=True).returncode != 0:
        sys.exit("%s: build failed" % name)
    return exe


def main():
    devcmd = find_vs()
    failed = 0
    for name, sources, includes in TESTS:
        exe = build(devcmd, name, sources, includes)
        if subprocess.run([exe]).returncode != 0:
            failed += 1
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
