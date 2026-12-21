"""Reference instruction-set simulator for BZBZ (RV32IM).

The RTL is checked against this model: same program in, same registers / memory / UART text out.
It is deliberately written straight from the ISA manual, with no shared code with the RTL.

    python sw/bzbz_iss.py program.hex
"""
import argparse

MASK = 0xFFFFFFFF
RAM_BYTES = 32 * 1024
LED, UART, CYCLES = 0x80000000, 0x80000004, 0x80000008
MTIME, MTIMECMP, IRQ = 0x80000010, 0x80000018, 0x80000020   # 64-bit timer, external IRQ line (testbench)
MISA = 0x40001100                                            # RV32 I + M
CSR_NAMES = {0x300: "mstatus", 0x304: "mie", 0x305: "mtvec", 0x340: "mscratch", 0x341: "mepc",
             0x342: "mcause", 0x343: "mtval"}


def sx(value, bits):
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> (bits - 1) else value


def s32(v):
    return sx(v, 32)


class Halt(Exception):
    pass


class Trap(Exception):
    pass


class Exc(Exception):
    """A synchronous exception: becomes a trap to mtvec, or stops the model when no handler is set."""
    def __init__(self, cause, tval=0):
        super().__init__(cause)
        self.cause, self.tval = cause, tval


class ISS:
    def __init__(self, image):
        self.mem = bytearray(RAM_BYTES)
        self.mem[:len(image)] = image
        self.x = [0] * 32
        self.pc = 0
        self.instret = 0
        self.uart = bytearray()
        self.led = 0
        self.csr = dict.fromkeys(CSR_NAMES.values(), 0)
        self.mpie = 0
        self.mtimecmp = (1 << 64) - 1
        self.irq = 0

    # mtime counts retired instructions here (the RTL counts cycles), so only programs whose
    # outcome does not depend on when an interrupt lands can be compared exactly
    @property
    def mtime(self):
        return self.instret

    def mip(self):
        return (int(self.mtime >= self.mtimecmp) << 7) | (self.irq << 11)

    @classmethod
    def from_hex(cls, path):
        words = [int(l, 16) for l in open(path) if l.strip()]
        return cls(b"".join(w.to_bytes(4, "little") for w in words))

    # ------------------------------------------------------------ memory
    def load(self, addr, size, signed):
        if addr % size:
            raise Exc(4, addr)
        if addr & 0x80000000:
            v = {LED: self.led, UART: 0, CYCLES: self.instret, MTIME: self.mtime & MASK, MTIME + 4: self.mtime >> 32,
                 MTIMECMP: self.mtimecmp & MASK, MTIMECMP + 4: self.mtimecmp >> 32, IRQ: self.irq}.get(addr & ~3, 0)
        else:
            a = addr % RAM_BYTES
            v = int.from_bytes(self.mem[a:a + size], "little")
        return sx(v, size * 8) & MASK if signed else v

    def store(self, addr, size, value):
        if addr % size:
            raise Exc(6, addr)
        if addr & 0x80000000:
            a = addr & ~3
            if a == UART:
                self.uart.append(value & 0xFF)
            elif a == LED:
                self.led = value & 0xFF
            elif a in (MTIMECMP, MTIMECMP + 4):
                sh = 32 * (a - MTIMECMP) // 4
                self.mtimecmp = (self.mtimecmp & ~(MASK << sh)) | ((value & MASK) << sh)
            elif a == IRQ:
                self.irq = value & 1
            return
        a = addr % RAM_BYTES
        self.mem[a:a + size] = (value & ((1 << (size * 8)) - 1)).to_bytes(size, "little")

    # ------------------------------------------------------------ traps
    def trap(self, cause, tval):
        if not self.csr["mtvec"]:  # no handler installed: ecall/ebreak end the program, anything else stops it
            if cause in (3, 11):
                self.instret += 1
                raise Halt()
            raise Trap(self.pc)
        self.csr.update(mepc=self.pc, mcause=cause, mtval=tval)
        self.mpie, self.csr["mstatus"] = (self.csr["mstatus"] >> 3) & 1, 0
        self.pc = self.csr["mtvec"]

    def csr_read(self, n):
        if n in (0xC00, 0xC80, 0xB00, 0xB80):
            return 0  # cycle counts are RTL-only
        if n in (0xC02, 0xB02):
            return self.instret & MASK
        if n in (0xC82, 0xB82):
            return self.instret >> 32
        if n == 0x300:
            return (self.csr["mstatus"] & 8) | (self.mpie << 7) | (3 << 11)
        if n == 0x301:
            return MISA
        if n == 0x344:
            return self.mip()
        if n == 0xF14:
            return 0
        return self.csr[CSR_NAMES[n]]

    def csr_write(self, n, v):
        if n == 0x300:
            self.csr["mstatus"], self.mpie = v & 8, (v >> 7) & 1
        elif n == 0x304:
            self.csr["mie"] = v & 0x880
        elif n in (0x305, 0x341):
            self.csr[CSR_NAMES[n]] = v & ~3
        elif n in CSR_NAMES:
            self.csr[CSR_NAMES[n]] = v & MASK
        # misa, mip and the mcycle/minstret family: writes are ignored

    # ------------------------------------------------------------ execute one instruction
    def step(self):
        pending = self.csr["mie"] & self.mip()
        if self.csr["mtvec"] and self.csr["mstatus"] & 8 and pending:
            self.trap(0x8000000B if pending & 0x800 else 0x80000007, 0)
            return
        try:
            self.execute()
        except Exc as e:
            self.trap(e.cause, e.tval)

    def execute(self):
        ins = int.from_bytes(self.mem[self.pc % RAM_BYTES:self.pc % RAM_BYTES + 4], "little")
        op, rd, f3 = ins & 0x7F, (ins >> 7) & 31, (ins >> 12) & 7
        rs1, rs2, f7 = (ins >> 15) & 31, (ins >> 20) & 31, ins >> 25
        a, b = self.x[rs1], self.x[rs2]
        imm_i = sx(ins >> 20, 12)
        imm_s = sx(((ins >> 25) << 5) | ((ins >> 7) & 31), 12)
        imm_b = sx((((ins >> 31) & 1) << 12) | (((ins >> 7) & 1) << 11) | (((ins >> 25) & 63) << 5) |
                   (((ins >> 8) & 15) << 1), 13)
        imm_u = ins & 0xFFFFF000
        imm_j = sx((((ins >> 31) & 1) << 20) | (((ins >> 12) & 255) << 12) | (((ins >> 20) & 1) << 11) |
                   (((ins >> 21) & 1023) << 1), 21)
        next_pc = (self.pc + 4) & MASK
        result = None

        if op == 0x37:
            result = imm_u
        elif op == 0x17:
            result = (self.pc + imm_u) & MASK
        elif op == 0x6F:
            result, next_pc = next_pc, self.target(self.pc + imm_j)
        elif op == 0x67 and f3 == 0:
            result, next_pc = next_pc, self.target((a + imm_i) & ~1)
        elif op == 0x63:
            taken = {0: a == b, 1: a != b, 4: s32(a) < s32(b), 5: s32(a) >= s32(b),
                     6: a < b, 7: a >= b}.get(f3)
            if taken is None:
                raise Exc(2, ins)
            if taken:
                next_pc = self.target(self.pc + imm_b)
        elif op == 0x03:
            size, signed = {0: (1, True), 1: (2, True), 2: (4, False), 4: (1, False), 5: (2, False)}.get(f3, (0, 0))
            if not size:
                raise Exc(2, ins)
            result = self.load((a + imm_i) & MASK, size, signed)
        elif op == 0x23:
            if f3 > 2:
                raise Exc(2, ins)
            self.store((a + imm_s) & MASK, 1 << f3, b)
        elif op in (0x13, 0x33):
            imm_op = op == 0x13
            y = imm_i & MASK if imm_op else b
            if not imm_op and f7 == 1:
                result = self.muldiv(f3, a, b)
            else:
                if imm_op:   # only the shifts constrain funct7; SRAI is the one that may set bit 5
                    legal = f3 not in (1, 5) or f7 == 0 or (f3 == 5 and f7 == 0x20)
                    alt = f3 == 5 and f7 == 0x20
                else:        # SUB and SRA are the only OP instructions with funct7 = 0x20
                    legal = f7 == 0 or (f7 == 0x20 and f3 in (0, 5))
                    alt = f7 == 0x20
                if not legal:
                    raise Exc(2, ins)
                sh = y & 31
                result = {0: (a - y) if alt else (a + y), 1: a << sh, 2: int(s32(a) < s32(y)), 3: int(a < y),
                          4: a ^ y, 5: (s32(a) >> sh) if alt else (a >> sh), 6: a | y, 7: a & y}[f3] & MASK
        elif op == 0x0F:
            pass
        elif op == 0x73:
            if ins == 0x00000073:
                raise Exc(11)
            if ins == 0x00100073:
                raise Exc(3)
            if ins == 0x30200073:  # mret
                next_pc = self.csr["mepc"]
                self.csr["mstatus"], self.mpie = self.mpie << 3, 1
            elif ins == 0x10500073:  # wfi: a nop is a legal implementation
                pass
            elif f3 in (0, 4):
                raise Exc(2, ins)
            else:
                n = ins >> 20
                known = n in CSR_NAMES or n in (0x301, 0x344, 0xF14, 0xC00, 0xC80, 0xC02, 0xC82,
                                                0xB00, 0xB80, 0xB02, 0xB82)
                src = rs1 if f3 & 4 else a
                writes = (f3 & 3) == 1 or rs1 != 0
                if not known or (writes and n >> 10 == 3):  # 0xC.., 0xF..: read-only
                    raise Exc(2, ins)
                old = self.csr_read(n)
                if writes:
                    self.csr_write(n, {1: src, 2: old | src, 3: old & ~src}[f3 & 3])
                result = old
        else:
            raise Exc(2, ins)

        if result is not None and rd:
            self.x[rd] = result & MASK
        self.pc = next_pc
        self.instret += 1

    def target(self, addr):
        addr &= MASK
        if addr & 3:
            raise Exc(0, addr)
        return addr

    @staticmethod
    def muldiv(f3, a, b):
        if f3 < 4:
            sa = s32(a) if f3 in (1, 2) else a
            sb = s32(b) if f3 == 1 else b
            p = sa * sb
            return (p if f3 == 0 else p >> 32) & MASK
        signed = f3 in (4, 6)
        if b == 0:
            return MASK if f3 in (4, 5) else a
        if signed:
            x, y = s32(a), s32(b)
            q = abs(x) // abs(y) * (1 if (x < 0) == (y < 0) else -1)
            r = x - q * y
            return (q if f3 == 4 else r) & MASK
        return (a // b) if f3 == 5 else (a % b)

    def run(self, max_steps=5_000_000):
        try:
            for _ in range(max_steps):
                self.step()
        except Halt:
            return "halt"
        except Trap:
            return "trap"
        return "timeout"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("hex")
    a = ap.parse_args()
    iss = ISS.from_hex(a.hex)
    status = iss.run()
    print(iss.uart.decode(errors="replace"), end="")
    print(f"\n[{status}] instret={iss.instret} pc={iss.pc:08x}")
    for i in range(0, 32, 4):
        print("  ".join(f"x{j:<2}={iss.x[j]:08x}" for j in range(i, i + 4)))


if __name__ == "__main__":
    main()
