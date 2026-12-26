"""Bench tester for the PCA9685 servo board, run on the Raspberry Pi.

    python3 bench_pca9685.py            # interactive, one leg on channels 0, 1, 2

No extra packages: it talks to /dev/i2c-1 directly. Every servo starts limp. Commands:

    c 0            centre channel 0 (1500 us)
    0 1400         move channel 0 to 1400 us (moves are ramped, never a jump)
    + 1 / - 1      nudge channel 1 by 10 us
    o 2            channel 2 limp (no signal)
    o              all channels limp
    s              show every channel's pulse
    q              quit (all channels go limp)

Pulses are kept inside a safe window (1200-1800 us, about +-45 degrees) unless you start with
--wide. Channels 0, 1, 2 are hip yaw, hip lift and knee on the bench leg.
"""

from __future__ import annotations

import argparse
import os
import sys
import time

I2C_SLAVE = 0x0703
MODE1, PRESCALE, LED0_ON_L = 0x00, 0xFE, 0x06
OSC_HZ = 25_000_000
SERVO_HZ = 50
NAMES = {0: "hip yaw", 1: "hip lift", 2: "knee"}


def prescale(freq_hz: float = SERVO_HZ, osc_hz: float = OSC_HZ) -> int:
    return round(osc_hz / (4096 * freq_hz)) - 1


def us_to_ticks(us: float, freq_hz: float = SERVO_HZ) -> int:
    """Pulse width in microseconds -> 12-bit off-tick at the given PWM frequency."""
    period_us = 1_000_000 / freq_hz
    return max(0, min(4095, round(us / period_us * 4096)))


class PCA9685:
    def __init__(self, bus: int = 1, addr: int = 0x40, write=None):
        self._fd = None
        self._write = write
        if write is None:
            import fcntl  # Linux/macOS only; imported here so the tests also run on Windows

            self._fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
            fcntl.ioctl(self._fd, I2C_SLAVE, addr)
            self._write = lambda data: os.write(self._fd, bytes(data))
        self._init()

    def _reg(self, reg: int, *values: int) -> None:
        self._write([reg, *values])

    def _init(self) -> None:
        self._reg(MODE1, 0x10)  # sleep, so the prescaler can be set
        self._reg(PRESCALE, prescale())
        self._reg(MODE1, 0x20)  # wake, register auto-increment
        time.sleep(0.005)
        self.all_off()

    def pulse(self, ch: int, us: float | None) -> None:
        """Set channel `ch` to a pulse of `us` microseconds, or limp (no pulse) if None."""
        base = LED0_ON_L + 4 * ch
        if us is None:
            self._reg(base, 0, 0, 0, 0x10)  # full-off bit
        else:
            off = us_to_ticks(us)
            self._reg(base, 0, 0, off & 0xFF, off >> 8)

    def all_off(self) -> None:
        for ch in range(16):
            self.pulse(ch, None)

    def close(self) -> None:
        if self._fd is not None:
            os.close(self._fd)


class Bench:
    STEP_US, RATE_US_S = 10, 300  # nudge size; ramp speed

    def __init__(self, board: PCA9685, lo: float, hi: float, sleep=time.sleep):
        self.board, self.lo, self.hi, self.sleep = board, lo, hi, sleep
        self.pos: dict[int, float | None] = {}

    def move(self, ch: int, target: float) -> float:
        target = max(self.lo, min(self.hi, target))
        cur = self.pos.get(ch)
        if cur is None:  # limp servo: its real position is unknown, so start at the target
            cur = target
        steps = max(1, round(abs(target - cur) / (self.RATE_US_S * 0.02)))
        for k in range(1, steps + 1):
            self.board.pulse(ch, cur + (target - cur) * k / steps)
            self.sleep(0.02)
        self.pos[ch] = target
        return target

    def limp(self, ch: int | None = None) -> None:
        chans = list(self.pos) if ch is None else [ch]
        if ch is None:
            self.board.all_off()
        for c in chans:
            if ch is not None:
                self.board.pulse(c, None)
            self.pos[c] = None

    def run(self, line: str) -> str:
        t = line.split()
        if not t:
            return ""
        try:
            if t[0] == "c":
                return f"ch {int(t[1])} -> {self.move(int(t[1]), 1500):.0f} us"
            if t[0] in "+-" and len(t) == 2:
                ch = int(t[1])
                base = self.pos.get(ch) or 1500
                d = self.STEP_US if t[0] == "+" else -self.STEP_US
                return f"ch {ch} -> {self.move(ch, base + d):.0f} us"
            if t[0] == "o":
                self.limp(int(t[1]) if len(t) > 1 else None)
                return "limp"
            if t[0] == "s":
                return (
                    "  ".join(
                        f"{c}:{p:.0f}" if p else f"{c}:limp" for c, p in sorted(self.pos.items())
                    )
                    or "all limp"
                )
            if len(t) == 2:
                ch, us = int(t[0]), float(t[1])
                got = self.move(ch, us)
                note = "" if got == us else f" (kept inside {self.lo:.0f}-{self.hi:.0f})"
                return f"ch {ch} -> {got:.0f} us{note}"
        except (ValueError, IndexError):
            pass
        return "? try: c 0 | 0 1400 | + 1 | - 1 | o 2 | o | s | q"


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x40)
    ap.add_argument(
        "--wide", action="store_true", help="allow 1000-2000 us (past the checked range)"
    )
    ap.add_argument(
        "--hold",
        action="store_true",
        help="on quit, leave the servos holding (the board keeps pulsing); run again to go limp",
    )
    a = ap.parse_args()
    board = PCA9685(addr=a.addr)
    lo, hi = (1000, 2000) if a.wide else (1200, 1800)
    bench = Bench(board, lo, hi)
    print(f"PCA9685 at {a.addr:#x} ready, every servo limp. Safe window {lo}-{hi} us.")
    print("Channels: " + ", ".join(f"{c} = {n}" for c, n in NAMES.items()) + ".  Type q to quit.")
    try:
        while True:
            line = input("> ").strip()
            if line == "q":
                break
            print(bench.run(line))
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        if a.hold:
            print("holding " + bench.run("s") + "  (run this tool again to go limp)")
        else:
            board.all_off()
            print("all limp, bye")
        board.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
