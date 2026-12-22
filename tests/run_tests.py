"""Assemble the firmware, boot the SoC in simulation and check what comes out of the UART.

    python tests/run_tests.py

Needs Icarus Verilog on PATH; OSS CAD Suite in ~/.dobby is picked up automatically.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sw"))
from bzbz_asm import Assembler, to_hex  # noqa: E402


def main():
    for d in (Path.home() / ".dobby" / "oss-cad-suite" / "bin", Path.home() / ".dobby" / "oss-cad-suite" / "lib"):
        if d.is_dir():
            os.environ["PATH"] = str(d) + os.pathsep + os.environ["PATH"]
    if not shutil.which("iverilog"):
        sys.exit("iverilog not found - install OSS CAD Suite (or run `dobby install-tools`)")
    (ROOT / "sw" / "hedwig.hex").write_text(to_hex(Assembler().assemble((ROOT / "sw" / "hedwig.S").read_text())))
    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    rtl = [str(p) for d in ("ip/bzbz", "ip/clanker") for p in sorted((ROOT / d).glob("*.v"))]
    subprocess.run(["iverilog", "-g2012", "-Wall", "-I", str(ROOT / "ip" / "bzbz"), "-s", "tb",
                    "-o", str(build / "tb.vvp"), str(ROOT / "sim" / "tb_hedwig.v"),
                    str(ROOT / "rtl" / "hedwig_soc.v"), str(ROOT / "rtl" / "hedwig_sdram.v"),
                    str(ROOT / "sim" / "sdram_model.v"), *rtl], check=True)
    r = subprocess.run(["vvp", "-n", str(build / "tb.vvp"), f"+prog={ROOT / 'sw' / 'hedwig.hex'}", "+novcd"],
                       capture_output=True, text=True)
    print("\n".join(l for l in r.stdout.splitlines() if not l.startswith(("WARNING", "VCD info"))).strip())
    expected = ("CPU, simple loop", "CPU, optimised loop", "Clanker, CPU copies", "Clanker, DMA", "PASS: all")
    ok = "\nPASS" in r.stdout and "ERROR" not in r.stdout and all(e in r.stdout for e in expected)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
