"""Build and run the PC test of the inspection sequence with MSVC (no board, no ESP-IDF).

    python firmware/test/run_test.py

Exit code 0 when every check passes. The build goes to <temp>/watchbtn_test.
"""
import glob
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
COMP = os.path.join(HERE, "..", "components", "inspect")
BUILD = os.path.join(tempfile.gettempdir(), "watchbtn_test")
SOURCES = [os.path.join(HERE, "seq_test.c"), os.path.join(COMP, "inspect_seq.c"), os.path.join(COMP, "inspect_recipe.c")]


def find_vs():
    roots = glob.glob(r"C:\Program Files\Microsoft Visual Studio\*\*") + glob.glob(
        r"C:\Program Files (x86)\Microsoft Visual Studio\*\*")
    for r in sorted(roots, reverse=True):
        cls = glob.glob(os.path.join(r, "VC", "Tools", "MSVC", "*", "bin", "Hostx64", "x64", "cl.exe"))
        devcmd = os.path.join(r, "Common7", "Tools", "VsDevCmd.bat")
        if cls and os.path.isfile(devcmd):
            return devcmd
    sys.exit("Visual Studio with the C++ tools (cl.exe) not found")


def main():
    os.makedirs(BUILD, exist_ok=True)
    exe = os.path.join(BUILD, "seq_test.exe")
    cl = 'cl /nologo /std:c17 /W4 /WX /wd4204 /wd4221 /D_CRT_SECURE_NO_WARNINGS /I"%s" /Fo"%s\\\\" /Fe"%s" %s' % (
        os.path.join(COMP, "include"), BUILD, exe, " ".join('"%s"' % s for s in SOURCES))
    # 2>nul: VsDevCmd prints "'vswhere.exe' is not recognized" on some installs; it still works.
    cmd = 'cmd /c ""%s" -arch=x64 -host_arch=x64 -no_logo 2>nul && %s"' % (find_vs(), cl)
    r = subprocess.run(cmd, shell=True)
    if r.returncode != 0:
        sys.exit("build failed")
    sys.exit(subprocess.run([exe]).returncode)


if __name__ == "__main__":
    main()
