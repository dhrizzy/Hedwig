"""Compile C (and assembly) for Hedwig with a RISC-V GCC and write a $readmemh image.

    python sw/c/build.py out.hex file.c [more.c ...] [-DNAME=VALUE ...]

Looks for riscv-none-elf-gcc (xPack) or riscv64-unknown-elf-gcc on PATH.
"""
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CFLAGS = ["-march=rv32im_zicsr", "-mabi=ilp32", "-O2", "-ffreestanding", "-nostartfiles",
          "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections", "-T", str(HERE / "link.ld")]


def gcc():
    for name in ("riscv-none-elf-gcc", "riscv64-unknown-elf-gcc"):
        if shutil.which(name):
            return name
    sys.exit("no RISC-V GCC on PATH (riscv-none-elf-gcc or riscv64-unknown-elf-gcc)")


def build(out, sources, extra=()):
    cc = gcc()
    elf = Path(out).with_suffix(".elf")
    subprocess.run([cc, *CFLAGS, *extra, "-o", str(elf), str(HERE / "crt0.S"), *map(str, sources), "-lgcc"],
                   check=True)
    binary = elf.with_suffix(".bin")
    subprocess.run([cc.replace("gcc", "objcopy"), "-O", "binary", str(elf), str(binary)], check=True)
    data = binary.read_bytes()
    data += bytes(-len(data) % 4)
    if len(data) > 32 * 1024:
        sys.exit(f"{out}: {len(data)} bytes does not fit in the 32 KiB RAM")
    Path(out).write_text("".join(f"{int.from_bytes(data[i:i + 4], 'little'):08x}\n" for i in range(0, len(data), 4)))
    return len(data)


if __name__ == "__main__":
    args = sys.argv[1:]
    flags = [a for a in args[1:] if a.startswith("-")]
    print(f"{args[0]}: {build(args[0], [a for a in args[1:] if not a.startswith('-')], flags)} bytes")
