"""A small two-pass RV32IM assembler for BZBZ programs.

    python sw/bzbz_asm.py program.S -o program.hex

Supports the full RV32I + M instruction set, the usual pseudo-instructions (li, la, mv, not,
neg, j, jr, call, ret, nop, beqz/bnez/..., bgt/ble/..., seqz/snez, csrr, rdcycle, rdinstret),
labels, `.equ NAME, value`, `.word`, `.byte`, `.string`/`.asciz`, `.space N` and `.align N`.
Output is one 32-bit little-endian word per line, ready for $readmemh.
"""
import argparse
import re
import sys

ABI = ["zero", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "s0", "s1"] + [f"a{i}" for i in range(8)] + \
      [f"s{i}" for i in range(2, 12)] + [f"t{i}" for i in range(3, 7)]
REGS = {name: i for i, name in enumerate(ABI)}
REGS.update({f"x{i}": i for i in range(32)})
REGS["fp"] = 8

CSRS = {"cycle": 0xC00, "cycleh": 0xC80, "instret": 0xC02, "instreth": 0xC82,
        "mcycle": 0xB00, "mcycleh": 0xB80, "minstret": 0xB02, "minstreth": 0xB82,
        "mstatus": 0x300, "misa": 0x301, "mie": 0x304, "mtvec": 0x305, "mscratch": 0x340,
        "mepc": 0x341, "mcause": 0x342, "mtval": 0x343, "mip": 0x344, "mhartid": 0xF14}
CSR_OPS = {"csrrw": 1, "csrrs": 2, "csrrc": 3, "csrrwi": 5, "csrrsi": 6, "csrrci": 7}

R_TYPE = {  # name: (funct7, funct3)
    "add": (0x00, 0), "sub": (0x20, 0), "sll": (0x00, 1), "slt": (0x00, 2), "sltu": (0x00, 3),
    "xor": (0x00, 4), "srl": (0x00, 5), "sra": (0x20, 5), "or": (0x00, 6), "and": (0x00, 7),
    "mul": (0x01, 0), "mulh": (0x01, 1), "mulhsu": (0x01, 2), "mulhu": (0x01, 3),
    "div": (0x01, 4), "divu": (0x01, 5), "rem": (0x01, 6), "remu": (0x01, 7),
}
I_ARITH = {"addi": 0, "slti": 2, "sltiu": 3, "xori": 4, "ori": 6, "andi": 7}
SHIFTS = {"slli": (0x00, 1), "srli": (0x00, 5), "srai": (0x20, 5)}
LOADS = {"lb": 0, "lh": 1, "lw": 2, "lbu": 4, "lhu": 5}
STORES = {"sb": 0, "sh": 1, "sw": 2}
BRANCHES = {"beq": 0, "bne": 1, "blt": 4, "bge": 5, "bltu": 6, "bgeu": 7}


class AsmError(Exception):
    pass


def r_type(f7, rs2, rs1, f3, rd, op=0x33):
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op


def i_type(imm, rs1, f3, rd, op):
    if not -2048 <= imm <= 2047:
        raise AsmError(f"immediate {imm} does not fit in 12 bits")
    return ((imm & 0xFFF) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op


def s_type(imm, rs2, rs1, f3):
    if not -2048 <= imm <= 2047:
        raise AsmError(f"store offset {imm} does not fit in 12 bits")
    imm &= 0xFFF
    return ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((imm & 0x1F) << 7) | 0x23


def b_type(off, rs2, rs1, f3):
    if off % 2 or not -4096 <= off <= 4094:
        raise AsmError(f"branch target out of range ({off} bytes)")
    o = off & 0x1FFF
    return (((o >> 12) & 1) << 31) | (((o >> 5) & 0x3F) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | \
           (((o >> 1) & 0xF) << 8) | (((o >> 11) & 1) << 7) | 0x63


def u_type(imm20, rd, op):
    return ((imm20 & 0xFFFFF) << 12) | (rd << 7) | op


def j_type(off, rd):
    if off % 2 or not -(1 << 20) <= off < (1 << 20):
        raise AsmError(f"jump target out of range ({off} bytes)")
    o = off & 0x1FFFFF
    return (((o >> 20) & 1) << 31) | (((o >> 1) & 0x3FF) << 21) | (((o >> 11) & 1) << 20) | \
           (((o >> 12) & 0xFF) << 12) | (rd << 7) | 0x6F


def hi_lo(value):
    """Split a 32-bit constant for lui/addi (addi sign-extends, so round the upper part)."""
    value &= 0xFFFFFFFF
    lo = value & 0xFFF
    if lo >= 0x800:
        lo -= 0x1000
    hi = ((value - lo) >> 12) & 0xFFFFF
    return hi, lo


class Assembler:
    def __init__(self):
        self.symbols = {}

    # ------------------------------------------------------------ operand helpers
    def reg(self, tok):
        tok = tok.strip().lower()
        if tok not in REGS:
            raise AsmError(f"unknown register '{tok}'")
        return REGS[tok]

    def value(self, tok):
        tok = tok.strip()
        expr = re.sub(r"[A-Za-z_.][\w.]*", lambda m: str(self.symbols[m.group(0)])
                      if m.group(0) in self.symbols else m.group(0), tok)
        if re.search(r"[A-Za-z_]", re.sub(r"0[xXbB][0-9a-fA-F]+", "", expr)):
            raise AsmError(f"unknown symbol in '{tok}'")
        if not re.fullmatch(r"[\d\sxXa-fA-F+\-*/()<>|&~^]+", expr):
            raise AsmError(f"bad expression '{tok}'")
        return int(eval(expr, {"__builtins__": {}}))  # digits and operators only, checked above

    def mem_operand(self, tok):
        m = re.fullmatch(r"\s*(.*)\(\s*(\w+)\s*\)\s*", tok)
        if not m:
            raise AsmError(f"expected offset(reg), got '{tok}'")
        return (self.value(m.group(1)) if m.group(1).strip() else 0), self.reg(m.group(2))

    # ------------------------------------------------------------ sizing (pass 1)
    @staticmethod
    def li_is_short(tok):
        """One instruction only for a plain literal that fits addi; symbols always get lui+addi,
        so both passes agree on the size even for symbols defined further down."""
        tok = tok.strip()
        if not re.fullmatch(r"-?(0[xX][0-9a-fA-F]+|0[bB][01]+|\d+)", tok):
            return False
        return -2048 <= int(tok, 0) <= 2047

    def size(self, op, args):
        if op == "li":
            return 4 if self.li_is_short(args[1]) else 8
        if op == "la":
            return 8
        return 4

    # ------------------------------------------------------------ encode (pass 2)
    def encode(self, op, a, pc):
        rel = lambda t: self.value(t) - pc
        if op in R_TYPE:
            f7, f3 = R_TYPE[op]
            return [r_type(f7, self.reg(a[2]), self.reg(a[1]), f3, self.reg(a[0]))]
        if op in I_ARITH:
            return [i_type(self.value(a[2]), self.reg(a[1]), I_ARITH[op], self.reg(a[0]), 0x13)]
        if op in SHIFTS:
            f7, f3 = SHIFTS[op]
            sh = self.value(a[2])
            if not 0 <= sh < 32:
                raise AsmError(f"shift amount {sh} out of range")
            return [r_type(f7, sh, self.reg(a[1]), f3, self.reg(a[0]), 0x13)]
        if op in LOADS:
            off, base = self.mem_operand(a[1])
            return [i_type(off, base, LOADS[op], self.reg(a[0]), 0x03)]
        if op in STORES:
            off, base = self.mem_operand(a[1])
            return [s_type(off, self.reg(a[0]), base, STORES[op])]
        if op in BRANCHES:
            return [b_type(rel(a[2]), self.reg(a[1]), self.reg(a[0]), BRANCHES[op])]
        if op == "lui":
            return [u_type(self.value(a[1]), self.reg(a[0]), 0x37)]
        if op == "auipc":
            return [u_type(self.value(a[1]), self.reg(a[0]), 0x17)]
        if op == "jal":
            rd, target = (1, a[0]) if len(a) == 1 else (self.reg(a[0]), a[1])
            return [j_type(rel(target), rd)]
        if op == "jalr":
            if len(a) == 1:
                return [i_type(0, self.reg(a[0]), 0, 1, 0x67)]
            if len(a) == 2:
                off, base = self.mem_operand(a[1])
                return [i_type(off, base, 0, self.reg(a[0]), 0x67)]
            return [i_type(self.value(a[2]), self.reg(a[1]), 0, self.reg(a[0]), 0x67)]
        if op == "ecall":
            return [0x00000073]
        if op == "ebreak":
            return [0x00100073]
        if op == "fence":
            return [0x0FF0000F]
        if op == "mret":
            return [0x30200073]
        if op == "wfi":
            return [0x10500073]
        csr_pseudo = {"csrr": ("csrrs", lambda: [a[0], a[1], "x0"]),
                      "csrw": ("csrrw", lambda: ["x0", a[0], a[1]]),
                      "csrs": ("csrrs", lambda: ["x0", a[0], a[1]]),
                      "csrc": ("csrrc", lambda: ["x0", a[0], a[1]]),
                      "csrwi": ("csrrwi", lambda: ["x0", a[0], a[1]])}
        if op in csr_pseudo:
            op, a = csr_pseudo[op][0], csr_pseudo[op][1]()
        if op in CSR_OPS:
            if len(a) == 2:  # older two-operand "csrrs rd, csr" form
                a = [a[0], a[1], "x0"]
            name = a[1].strip().lower()
            csr = CSRS[name] if name in CSRS else self.value(a[1])
            src = self.value(a[2]) & 31 if CSR_OPS[op] & 4 else self.reg(a[2])
            return [(csr << 20) | (src << 15) | (CSR_OPS[op] << 12) | (self.reg(a[0]) << 7) | 0x73]
        if op in ("rdcycle", "rdcycleh", "rdinstret", "rdinstreth"):
            return [(CSRS[op[2:]] << 20) | (2 << 12) | (self.reg(a[0]) << 7) | 0x73]
        # ---- pseudo-instructions
        if op == "nop":
            return [i_type(0, 0, 0, 0, 0x13)]
        if op == "li":
            rd, v = self.reg(a[0]), self.value(a[1])
            if self.li_is_short(a[1]):
                return [i_type(v, 0, 0, rd, 0x13)]
            hi, lo = hi_lo(v)
            return [u_type(hi, rd, 0x37), i_type(lo, rd, 0, rd, 0x13)]
        if op == "la":
            rd = self.reg(a[0])
            hi, lo = hi_lo(self.value(a[1]))
            return [u_type(hi, rd, 0x37), i_type(lo, rd, 0, rd, 0x13)]
        if op == "mv":
            return [i_type(0, self.reg(a[1]), 0, self.reg(a[0]), 0x13)]
        if op == "not":
            return [i_type(-1, self.reg(a[1]), 4, self.reg(a[0]), 0x13)]
        if op == "neg":
            return [r_type(0x20, self.reg(a[1]), 0, 0, self.reg(a[0]))]
        if op == "seqz":
            return [i_type(1, self.reg(a[1]), 3, self.reg(a[0]), 0x13)]
        if op == "snez":
            return [r_type(0, self.reg(a[1]), 0, 3, self.reg(a[0]))]
        if op == "j":
            return [j_type(rel(a[0]), 0)]
        if op == "call":
            return [j_type(rel(a[0]), 1)]
        if op == "jr":
            return [i_type(0, self.reg(a[0]), 0, 0, 0x67)]
        if op == "ret":
            return [i_type(0, 1, 0, 0, 0x67)]
        zero_br = {"beqz": ("beq", 0), "bnez": ("bne", 0), "bltz": ("blt", 0), "bgez": ("bge", 0),
                   "blez": ("bge", 1), "bgtz": ("blt", 1)}
        if op in zero_br:
            base, swap = zero_br[op]
            r = self.reg(a[0])
            rs1, rs2 = (0, r) if swap else (r, 0)
            return [b_type(rel(a[1]), rs2, rs1, BRANCHES[base])]
        swapped = {"bgt": "blt", "ble": "bge", "bgtu": "bltu", "bleu": "bgeu"}
        if op in swapped:
            return [b_type(rel(a[2]), self.reg(a[0]), self.reg(a[1]), BRANCHES[swapped[op]])]
        raise AsmError(f"unknown instruction '{op}'")

    # ------------------------------------------------------------ driver
    def parse(self, text):
        items = []  # (line_no, kind, payload)
        for n, raw in enumerate(text.splitlines(), 1):
            line = raw.split("#")[0].split("//")[0].strip() if '"' not in raw else self._strip_comment(raw)
            while ":" in line and re.match(r"^[A-Za-z_.][\w.]*\s*:", line):
                label, line = line.split(":", 1)
                items.append((n, "label", label.strip()))
                line = line.strip()
            if not line:
                continue
            op, _, rest = line.partition(" ")
            items.append((n, op.lower(), rest.strip()))
        return items

    @staticmethod
    def _strip_comment(raw):
        out, in_str = [], False
        for i, ch in enumerate(raw):
            if ch == '"':
                in_str = not in_str
            if not in_str and (ch == "#" or raw[i:i + 2] == "//"):
                break
            out.append(ch)
        return "".join(out).strip()

    @staticmethod
    def split_args(rest):
        return [x.strip() for x in re.split(r",(?![^(]*\))", rest)] if rest else []

    def data_bytes(self, op, rest, pc):
        if op == ".word":
            return b"".join((self.value(x) & 0xFFFFFFFF).to_bytes(4, "little") for x in self.split_args(rest))
        if op == ".byte":
            return bytes(self.value(x) & 0xFF for x in self.split_args(rest))
        if op in (".string", ".asciz"):
            s = rest.strip()
            if not (s.startswith('"') and s.endswith('"')):
                raise AsmError("expected a quoted string")
            return s[1:-1].encode().decode("unicode_escape").encode("latin-1") + b"\0"
        if op == ".space":
            return bytes(self.value(rest))
        if op == ".align":
            n = 1 << self.value(rest)
            return bytes((-pc) % n)
        raise AsmError(f"unknown directive {op}")

    def assemble(self, text):
        items = self.parse(text)
        # pass 1: addresses of labels
        pc = 0
        for n, op, rest in items:
            try:
                if op == "label":
                    if rest in self.symbols:
                        raise AsmError(f"label '{rest}' defined twice")
                    self.symbols[rest] = pc
                elif op == ".equ":
                    name, val = self.split_args(rest)
                    self.symbols[name] = self.value(val)
                elif op.startswith("."):
                    pc += len(self.data_bytes(op, rest, pc)) if op != ".word" else 4 * len(self.split_args(rest))
                else:
                    pc += self.size(op, self.split_args(rest))
            except AsmError as e:
                raise AsmError(f"line {n}: {e}") from None
        # pass 2: emit
        image, pc = bytearray(), 0
        for n, op, rest in items:
            try:
                if op in ("label", ".equ"):
                    continue
                if op.startswith("."):
                    chunk = self.data_bytes(op, rest, pc)
                else:
                    words = self.encode(op, self.split_args(rest), pc)
                    chunk = b"".join(w.to_bytes(4, "little") for w in words)
                image += chunk
                pc += len(chunk)
            except AsmError as e:
                raise AsmError(f"line {n}: {e}") from None
            except KeyError as e:
                raise AsmError(f"line {n}: unknown symbol {e}") from None
        image += bytes((-len(image)) % 4)
        return bytes(image)


def to_hex(image):
    return "".join(f"{int.from_bytes(image[i:i + 4], 'little'):08x}\n" for i in range(0, len(image), 4))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("source")
    ap.add_argument("-o", "--output", required=True)
    a = ap.parse_args()
    try:
        image = Assembler().assemble(open(a.source).read())
    except AsmError as e:
        sys.exit(f"{a.source}: {e}")
    with open(a.output, "w") as f:
        f.write(to_hex(image))
    print(f"{a.output}: {len(image)} bytes")


if __name__ == "__main__":
    main()
