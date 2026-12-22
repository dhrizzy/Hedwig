"""Build the MNIST firmware with GCC, boot it on the SoC in simulation and check the result.

    python tests/run_mnist.py

Needs a RISC-V GCC (see sw/c/build.py) and Icarus Verilog. sw/c/mnist_data.h comes from
nn/train.py and is committed, so PyTorch is only needed to retrain.
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sw" / "c"), str(ROOT / "tests")]
import build  # noqa: E402
import run_tests  # noqa: E402


def main():
    out = ROOT / "build"
    out.mkdir(exist_ok=True)
    hexfile = out / "mnist.hex"
    size = build.build(hexfile, [ROOT / "sw" / "c" / "mnist.c"], [f"-I{ROOT / 'sw' / 'c'}"])
    print(f"mnist firmware: {size} bytes")
    rtl = [str(p) for d in ("ip/bzbz", "ip/clanker") for p in sorted((ROOT / d).glob("*.v"))]
    subprocess.run(["iverilog", "-g2012", "-Wall", "-I", str(ROOT / "ip" / "bzbz"), "-s", "tb",
                    "-o", str(out / "tb.vvp"), str(ROOT / "sim" / "tb_hedwig.v"),
                    str(ROOT / "rtl" / "hedwig_soc.v"), str(ROOT / "rtl" / "hedwig_sdram.v"),
                    str(ROOT / "sim" / "sdram_model.v"), *rtl], check=True)
    log = out / "mnist.log"
    with open(log, "w") as f:  # relative paths: vvp on Windows wrote nothing with absolute ones here
        subprocess.run(["vvp", "-n", "build/tb.vvp", "+prog=build/mnist.hex", "+novcd", "+max=20000000"],
                       stdout=f, stderr=subprocess.STDOUT, cwd=ROOT)
    text = log.read_text()
    print("\n".join(l for l in text.splitlines() if l.strip() and not l.startswith(("WARNING", "VCD"))))
    ok = re.search(r"^PASS$", text, re.M) and "ERROR" not in text and "PASS: both match" in text
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
