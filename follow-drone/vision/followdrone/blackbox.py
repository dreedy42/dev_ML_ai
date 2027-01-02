"""The flight logger: a program of its own that writes down what the Pi was doing, ten times a second.

It answers one question: when the follow program freezes, was it the whole Pi, the AI HAT, the camera, the memory
card or the follow program itself? The run log (telemetry.RunLog) cannot tell, because it stops with the program.

    followdrone.app      writes one number into shared memory at each step of its loop: mark(CHIP) and so on.
                         That is all it does. It never waits for the logger and never looks at it again.
    this file, run       reads those numbers and the Pi's own counters, keeps them in memory, and saves them
    as a program         every two seconds to logs/box_*.csv, from a second thread, so a slow card cannot stop it.

Read a log with:   python3 -m followdrone.blackbox logs/box_20270101_144438.csv

Only the standard library is used here, and the program is started by its file name, so that it stays small.
"""
from __future__ import annotations

import csv
import io
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from array import array
from pathlib import Path

# The steps of the follow loop. Each has one place in the shared memory for the moment it last began.
STARTING, CAMERA, LINK, FIND, CHIP, BOXES, STEER, SEND, SAVE, ENDED = range(10)
STEPS = ("starting", "camera", "link", "find", "chip", "boxes", "steer", "send", "save", "ended")
BEAT = 10                       # the stall stop, a second thread of the follow program, was alive
HANDLED = 11                    # a picture was completely dealt with
PICTURES = 12                   # how many so far
PLACES = 13

EVERY_S = 0.1                   # one sample
SAVE_S = 2.0                    # written to the card this often: a power cut loses no more than about this
STALL_S = 0.25                  # longer than this without a finished picture is a freeze (normal is 0.03)
MAX_FILE = 40_000_000           # bytes; a new file is started after this (about two hours)
MAX_ALL = 200_000_000           # bytes for all box_*.csv together: the oldest are deleted
MIN_FREE = 300_000_000          # bytes that always stay free on the card

_marks = array("d", [0.0] * PLACES)         # until a logger is started the marks go nowhere


def mark(step: int, _now=time.monotonic):
    """The follow program is now at this step."""
    _marks[step] = _now()


def handled(pictures: int, _now=time.monotonic):
    """One more picture is completely dealt with."""
    _marks[HANDLED] = _now()
    _marks[PICTURES] = pictures


class Box:
    """The follow program's side: starts the logger and tells it when the run is over. Never raises.

    error says what is wrong, if anything is. The run goes on all the same.
    """

    def __init__(self, folder: str):
        global _marks
        self.child, self.error = None, ""
        try:
            fd = os.memfd_create("follow-steps", os.MFD_CLOEXEC)
            try:
                import mmap
                os.ftruncate(fd, 8 * PLACES)
                places = memoryview(mmap.mmap(fd, 8 * PLACES)).cast("d")
                places[STARTING] = time.monotonic()
                self.child = subprocess.Popen(
                    [sys.executable, "-I", "-S", str(Path(__file__).resolve()), "--record", str(fd), str(os.getpid()),
                     str(Path(folder).resolve())],
                    pass_fds=(fd,), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    start_new_session=True)
                _marks = places
                room = os.statvfs(folder if os.path.isdir(folder) else ".")
                if room.f_bavail * room.f_frsize < MIN_FREE:
                    self.error = "the card is nearly full, so it saves nothing"
            finally:
                os.close(fd)
        except Exception as e:                  # also on Windows, which has no memfd_create
            self.error = f"{type(e).__name__}: {e}"

    def close(self):
        """The run is over. The logger saves the rest by itself; waiting for it is only tidiness."""
        global _marks
        if self.child is None:
            return
        self.error = "it stopped before the run was over" if self.child.poll() is not None and not _marks[ENDED] else ""
        mark(ENDED)
        _marks = array("d", [0.0] * PLACES)
        try:
            self.child.wait(1.0)
        except subprocess.TimeoutExpired:
            pass


# ---------------------------------------------------------------- the logger

FIELDS = ["t",                  # seconds on the same clock as t in run_*.csv
          "late_ms",            # how much later than planned this sample came: large when the whole Pi stood still
          "starved_ms",         # part of that the logger spent waiting for a free processor
          "step", "step_ms",    # where the follow program is, and for how long already
          "pictures", "quiet_ms",       # pictures dealt with so far, and how long ago the last one was
          "beat_ms",            # how long ago the follow program's second thread ran (only with --live)
          "state", "wchan",     # its main thread: R running, S waiting, D stuck in the kernel; and what it waits in
          "ran_ms", "queued_ms",        # its main thread: processor time used, and time spent waiting for a processor
          "card_reads",         # memory pages the program had to fetch back from the card
          "follow_mb", "cpu_pct", "busiest_pct", "blocked", "free_mb", "dirty_mb", "swap_mb",
          "disk_busy_ms", "disk_waiting", "read_kb", "write_kb",
          "chip_irqs", "camera_irqs",   # answers from the AI HAT and the camera since the last sample
          "cpu_c", "cpu_mhz", "volts", "throttled",     # throttled: vcgencmd's number, see flags()
          "save_ms",            # longest time a save to the card took since the last sample
          "note"]
THROTTLED = {0: "low voltage now", 1: "slowed down now", 2: "slowed down now", 3: "hot now",
             16: "low voltage earlier", 17: "slowed down earlier", 18: "slowed down earlier", 19: "hot earlier"}


def flags(text: str) -> str:
    """vcgencmd's throttled number in words."""
    try:
        n = int(text, 16)
    except ValueError:
        return ""
    return ", ".join(dict.fromkeys(words for bit, words in THROTTLED.items() if n >> bit & 1))


class Counters:
    """Files in /proc and /sys that are kept open and read again and again. One that is missing stays empty."""

    def __init__(self):
        self.fds = {}

    def read(self, path: str, size: int = 4096, whole: bool = False) -> str:
        """whole: the kernel hands out a long list in pieces, so ask until there is no more."""
        fd = self.fds.get(path)
        try:
            if fd is None:
                fd = self.fds[path] = os.open(path, os.O_RDONLY | os.O_CLOEXEC)
            if fd < 0:
                return ""
            data = piece = os.pread(fd, size, 0)
            while whole and piece:
                piece = os.pread(fd, size, len(data))
                data += piece
            return data.decode("ascii", "replace")
        except OSError:
            if fd is None:
                self.fds[path] = -1
            return ""


def disk_of(folder: str) -> str:
    """The /sys folder of the disk the logs are on."""
    try:
        dev = os.stat(folder).st_dev
        here = Path(f"/sys/dev/block/{os.major(dev)}:{os.minor(dev)}").resolve()
        return str(here.parent if (here / "partition").exists() else here)
    except OSError:
        return "/nowhere"


def thread_lines(pid: int, before: dict) -> list:
    """Every thread of the follow program: name, state, what it waits in, processor ticks since the last look."""
    lines = []
    try:
        tids = os.listdir(f"/proc/{pid}/task")
    except OSError:
        return lines
    for tid in tids[:64]:
        try:
            with open(f"/proc/{pid}/task/{tid}/stat") as f:
                name, rest = f.read().rsplit(")", 1)
            with open(f"/proc/{pid}/task/{tid}/wchan") as f:
                where = f.read()
        except OSError:
            continue
        rest = rest.split()
        ticks = int(rest[11]) + int(rest[12])
        lines.append(f"{name.split('(', 1)[1]}/{tid} {rest[0]} {where} +{ticks - before.get(tid, ticks)}")
        before[tid] = ticks
    return lines


def processes() -> dict:
    """pid: (name, state, processor ticks) of everything that runs."""
    out = {}
    for pid in os.listdir("/proc"):
        if pid.isdigit():
            try:
                with open(f"/proc/{pid}/stat") as f:
                    name, rest = f.read().rsplit(")", 1)
            except OSError:
                continue
            rest = rest.split()
            out[pid] = name.split("(", 1)[1], rest[0], int(rest[11]) + int(rest[12])
    return out


def busy_processes(now: dict, before: dict) -> str:
    used = sorted(((v[2] - before[k][2] if k in before else v[2], v[0]) for k, v in now.items()), reverse=True)
    stuck = [v[0] for v in now.values() if v[1] == "D"]
    return ("busy: " + ", ".join(f"{name} {ticks}" for ticks, name in used[:4] if ticks > 0)
            + ("; stuck in the kernel: " + ", ".join(stuck[:6]) if stuck else ""))


class Firmware:
    """The Pi's own voltage and throttling numbers, asked as vcgencmd does but without starting a program."""
    ROOM = 992

    def __init__(self):
        self.volts = self.throttled = ""
        self.fd = -1
        for path in ("/dev/vcio_gencmd", "/dev/vcio"):      # since 2026 an ordinary user may only open the first
            try:
                self.fd = os.open(path, os.O_RDWR | os.O_CLOEXEC)
                break
            except OSError:
                pass

    def ask(self, text: str) -> str:
        import fcntl
        import struct
        # One message: size, request, tag "general command", room, used, error number, text, end. It has to stay
        # within 1024 bytes: with a longer one Python stops all threads while the firmware thinks about it.
        message = bytearray(struct.pack("=6I", self.ROOM + 28, 0, 0x00030080, self.ROOM, 0, 0)
                            + text.encode().ljust(self.ROOM, b"\0") + bytes(4))
        fcntl.ioctl(self.fd, 0xC0086400 if sys.maxsize > 2 ** 32 else 0xC0046400, message, True)
        return bytes(message[24:24 + self.ROOM]).split(b"\0", 1)[0].decode("ascii", "replace")

    def watch(self, closing: threading.Event):
        while self.fd >= 0 and not closing.wait(0.5):
            try:
                self.throttled = self.ask("get_throttled").partition("=")[2]
                found = re.search(r"=([\d.]+)V", self.ask("pmic_read_adc EXT5V_V"))
                self.volts = found[1] if found else ""
            except OSError:
                self.volts = self.throttled = ""        # no answer: better nothing than an old number


class Writer:
    """Saves the lines to the card from a thread of its own. The sampling goes on while the card is slow."""
    MOST_WAITING = 20_000               # lines kept while the card does not take them (about half an hour)

    def __init__(self, folder: str):
        self.folder = Path(folder)
        self.lines = queue.SimpleQueue()
        self.closing = threading.Event()
        self.slowest_s = 0.0
        self.file, self.size = None, 0
        self.stem, self.part = time.strftime("box_%Y%m%d_%H%M%S"), 1
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def put(self, line: str):
        if self.lines.qsize() < self.MOST_WAITING:
            self.lines.put(line)

    def close(self):
        self.lines.put(None)
        self.closing.set()
        self.thread.join(5.0)

    def _make_room(self):
        """Delete the oldest logs of this kind. False when the card is too full to write at all."""
        self.folder.mkdir(parents=True, exist_ok=True)
        logs = sorted(self.folder.glob("box_*.csv"), key=lambda p: p.stat().st_mtime)
        total = sum(p.stat().st_size for p in logs)
        while logs and total > MAX_ALL - MAX_FILE:
            total -= logs[0].stat().st_size
            logs.pop(0).unlink()
        room = os.statvfs(self.folder)
        return room.f_bavail * room.f_frsize > MIN_FREE

    def _open(self):
        while self.file is None:
            path = self.folder / (f"{self.stem}.csv" if self.part == 1 else f"{self.stem}_{self.part}.csv")
            self.part += 1                      # the Pi has no clock battery, so a time can come round twice
            try:
                self.file = open(path, "xb", buffering=0)
            except FileExistsError:
                pass
        self.size = self._write((",".join(FIELDS) + "\r\n").encode())

    def _write(self, data: bytes) -> int:
        done = 0
        while done < len(data):
            done += self.file.write(data[done:])
        return done

    def _save(self, data: bytes):
        """Raises OSError when the card does not take it."""
        if self.file is None or self.size > MAX_FILE:
            self._shut()
            if not self._make_room():
                raise OSError("the card is nearly full")
            self._open()
        self.size += self._write(data)
        os.fsync(self.file.fileno())

    def _shut(self):
        file, self.file = self.file, None
        if file is not None:
            try:
                file.close()
            except OSError:
                pass

    def _run(self):
        over, batch, pause = False, [], SAVE_S
        while not over:
            self.closing.wait(pause)
            while not self.lines.empty() and len(batch) < self.MOST_WAITING:
                line = self.lines.get()
                if line is None:
                    over = True
                    break
                batch.append(line)
            if not batch:
                continue
            start = time.monotonic()
            try:
                self._save("".join(batch).encode("utf-8", "replace"))
                batch, pause = [], SAVE_S
            except OSError:                     # a full or broken card: keep the lines, try a new file later
                self._shut()
                pause = min(2 * pause, 60.0)
            self.slowest_s = max(self.slowest_s, time.monotonic() - start)


def kernel_messages(notes: queue.SimpleQueue):
    """Everything the kernel says from now on. Needs the rights to read it; without them there is none."""
    try:
        fd = os.open("/dev/kmsg", os.O_RDONLY | os.O_CLOEXEC)
        os.lseek(fd, 0, os.SEEK_END)
    except OSError:
        fd = -1
    if fd >= 0:
        while True:
            try:
                text = os.read(fd, 8192).decode("utf-8", "replace")
            except BrokenPipeError:             # some were overwritten before they were read
                continue
            except OSError:
                break
            head, _, body = text.partition(";")
            when = head.split(",")[2]
            notes.put(f"kernel {int(when) / 1e6:.3f}: {body.splitlines()[0]}")
    try:                                        # an ordinary user may read them through the journal
        journal = subprocess.Popen(["journalctl", "-kf", "-n", "0", "-o", "short-monotonic"], stdin=subprocess.DEVNULL,
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    except OSError:
        return
    JOURNAL.append(journal)
    for line in journal.stdout:
        notes.put("kernel " + line.decode("utf-8", "replace").strip())


JOURNAL = []


def record(fd: int, pid: int, folder: str):
    """Sample until the follow program is done or gone."""
    import mmap
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, signal.SIG_IGN)        # a service that stops ends both: first the follow program, then this
    os.nice(10)                                 # gives way, but is not shut out: then it would seem that the Pi froze
    places = memoryview(mmap.mmap(fd, 8 * PLACES)).cast("d")
    writer, files, firmware, notes = Writer(folder), Counters(), Firmware(), queue.SimpleQueue()
    closing = threading.Event()
    threading.Thread(target=firmware.watch, args=(closing,), daemon=True).start()
    threading.Thread(target=kernel_messages, args=(notes,), daemon=True).start()
    disk = disk_of(folder)
    notes.put(f"follow program {pid}, started {time.strftime('%Y-%m-%d %H:%M:%S')}")
    row, line = io.StringIO(), None
    out = csv.writer(row)
    last, ticks, seen, t_seen = {}, {}, processes(), time.monotonic()
    tick_ms = 1000.0 / os.sysconf("SC_CLK_TCK")
    page_mb = os.sysconf("SC_PAGE_SIZE") / 1e6
    frozen = False
    due = time.monotonic()

    def since(name: str, value: float) -> float:
        """How much a counter has gone up since the last sample."""
        change = value - last.get(name, value)
        last[name] = value
        return change

    over = False
    while not over:
        due += EVERY_S
        wait = due - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        now = time.monotonic()
        late = now - due
        if late > EVERY_S:
            due = now                           # do not catch up with a burst of samples
        begun = list(places)
        over = begun[ENDED] > 0 or os.getppid() != pid
        step = max(range(ENDED + 1), key=begun.__getitem__)
        step_s = max(0.0, now - begun[step])
        quiet_s = max(0.0, now - begun[HANDLED]) if begun[PICTURES] else 0.0       # the first picture may take long
        own = files.read("/proc/self/schedstat").split()
        main = files.read(f"/proc/{pid}/task/{pid}/schedstat").split()
        stat = files.read(f"/proc/{pid}/stat").rpartition(")")[2].split()
        mem = dict(re.findall(r"^(\w+):\s+(\d+)", files.read("/proc/meminfo"), re.M))
        cpu_text = files.read("/proc/stat", 65536)
        cpus = [[int(v) for v in c.split()[1:9]] for c in cpu_text.splitlines() if c.startswith("cpu")]
        busy = []
        for i, c in enumerate(cpus):
            total, idle = since(f"all{i}", sum(c)), since(f"idle{i}", c[3] + c[4])
            busy.append(100.0 * (1.0 - idle / total) if total > 0 else 0.0)
        blocked = re.search(r"^procs_blocked (\d+)", cpu_text, re.M)
        io_now = [int(v) for v in files.read(disk + "/stat").split()]
        chip = camera = 0
        for text in files.read("/proc/interrupts", whole=True).splitlines():
            low = text.lower()
            if "hailo" in low or "cfe" in low:
                n = sum(int(v) for v in text.split(":", 1)[1].split()[:len(cpus) - 1] if v.isdigit())
                if "hailo" in low:
                    chip += n
                else:
                    camera += n

        # A freeze: write down every thread of the follow program, and who else was busy.
        if quiet_s > STALL_S and not over:
            threads = thread_lines(pid, ticks)
            notes.put("threads: " + "; ".join(threads))
            if not frozen:
                notes.put("FROZEN at " + STEPS[step])
            frozen = True
        elif frozen or late > STALL_S:
            notes.put("going again")
            frozen = False
            everything = processes()
            notes.put(busy_processes(everything, seen))
            seen, t_seen = everything, now
        elif now - t_seen > 5.0:
            thread_lines(pid, ticks)
            seen, t_seen = processes(), now

        said = []
        while not notes.empty() and len(said) < 20:
            said.append(notes.get())
        slowest, writer.slowest_s = writer.slowest_s, 0.0
        number = lambda v, n=0: "" if v is None else f"{v:.{n}f}"
        temp, mhz = (files.read(p).strip() for p in ("/sys/class/thermal/thermal_zone0/temp",
                                                     "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq"))
        out.writerow([
            f"{now:.3f}", number(late * 1000), number(since("own", int(own[1]) / 1e6)) if own else "",
            STEPS[step], number(step_s * 1000), number(begun[PICTURES]), number(quiet_s * 1000),
            number((now - begun[BEAT]) * 1000) if begun[BEAT] else "",
            stat[0] if stat else "gone", files.read(f"/proc/{pid}/wchan"),
            number(since("ran", int(main[0]) / 1e6)) if main else "", number(since("queued", int(main[1]) / 1e6)) if main else "",
            number(since("majflt", int(stat[9]))) if stat else "", number(int(stat[21]) * page_mb) if stat else "",
            number(busy[0]) if busy else "", number(max(busy[1:], default=0)) if busy else "", blocked[1] if blocked else "",
            number(int(mem.get("MemAvailable", 0)) / 1000), number(int(mem.get("Dirty", 0)) / 1000),
            number((int(mem.get("SwapTotal", 0)) - int(mem.get("SwapFree", 0))) / 1000),
            *([number(since("io", io_now[9])), io_now[8], number(since("rd", io_now[2]) / 2), number(since("wr", io_now[6]) / 2)]
              if len(io_now) > 9 else [""] * 4),
            number(since("chip", chip)), number(since("camera", camera)),
            number(int(temp) / 1000, 1) if temp else "", number(int(mhz) / 1000) if mhz else "",
            firmware.volts, firmware.throttled, number(slowest * 1000), " | ".join(said)])
        writer.put(row.getvalue())
        row.seek(0)
        row.truncate()
    closing.set()
    for journal in JOURNAL:
        journal.kill()
    writer.close()


# ---------------------------------------------------------------- reading a log

def load(path) -> list:
    """The rows of a log. The last line may be half a line, or nothing but zeros, after a power cut."""
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        rows = list(csv.DictReader(line.replace("\0", "") for line in f))
    return [r for r in rows if r.get("note") is not None and r["t"]]


def freezes(rows: list) -> list:
    """Every freeze, as the rows that belong to it: while no picture was finished, and the first row after it."""
    found, now, before = [], [], None
    for r in rows:
        if _n(r, "quiet_ms") > STALL_S * 1000:
            now.append(r)
        elif now or (_n(r, "late_ms") > STALL_S * 1000 and not _went_on(before, r)):
            found.append(now + [r])
            now = []
        before = r
    return found + ([now] if now else [])


def _went_on(before, row: dict) -> bool:
    """Pictures were finished while the logger itself was held up, so follow was not frozen (or had not begun)."""
    if before is None or not _n(row, "pictures"):
        return True
    return _n(row, "pictures") - _n(before, "pictures") > 10 * _n(row, "late_ms") / 1000


def _threads(event: list) -> str:
    """Threads of the follow program that did not just wait for a lock: one of them may have held it."""
    seen = {}
    for r in event:
        for note in r["note"].split(" | "):
            if note.startswith("threads: "):
                for text in note[9:].split("; "):
                    name, _, rest = text.partition(" ")
                    if "futex" not in rest or not rest.endswith("+0"):
                        seen[name] = rest.rsplit(" +", 1)[0]
    return ", ".join(f"{name} ({rest})" for name, rest in list(seen.items())[:6])


def _n(row: dict, name: str) -> float:
    try:
        return float(row[name])
    except (ValueError, TypeError):
        return 0.0


def _rate(rows: list, name: str) -> float:
    """A counter's rise per second over these rows."""
    return sum(_n(r, name) for r in rows) / max(sum(EVERY_S + _n(r, "late_ms") / 1000 for r in rows), EVERY_S)


def explain(event: list, rows: list) -> tuple:
    """(likely cause, what it rests on) of one freeze."""
    during = [r for r in event if _n(r, "quiet_ms") > STALL_S * 1000]
    normal = [r for r in rows if 0 < _n(r, "pictures") and _n(r, "quiet_ms") < STALL_S * 1000 > _n(r, "late_ms")]
    late, starved = max(_n(r, "late_ms") for r in event), max(_n(r, "starved_ms") for r in event)
    lasted = max([_n(r, "quiet_ms") for r in during] + [late])
    facts = []
    if late > 0.5 * lasted:
        facts.append(f"the logger stood still too, for {late / 1000:.1f} s")
        if starved > 0.5 * late:
            cause = "the processor was completely taken, so nothing else could run"
        else:
            cause = "the whole Pi stood still, such as from its power or the memory card"
        during = during or event
    else:
        steps = [r["step"] for r in during]
        step = max(set(steps), key=steps.count)
        states = [r["state"] for r in during]
        state = max(set(states), key=states.count)
        where = ", ".join(sorted({r["wchan"] for r in during if r["wchan"] not in ("", "0")}))
        facts.append(f"the logger kept going; follow was at the step '{step}', "
                     + {"R": "running", "S": "waiting", "D": "stuck in the kernel"}.get(state, state) + (f" in {where}" if where else ""))
        # the kernel only adds up the waiting when it is over, so the row after the freeze counts too
        ran, queued = sum(_n(r, "ran_ms") for r in during), sum(_n(r, "queued_ms") for r in event)
        answers = {}
        # where says little here: on the Pi a normal wait for the AI HAT looks just like a wait for a lock (futex)
        for name, title in (("chip_irqs", "AI HAT"), ("camera_irqs", "camera")):
            usual, then = _rate(normal, name), _rate(during[1:] or during, name)
            if usual > 1:
                answers[name] = then > 0.2 * usual
                facts.append(f"the {title} signalled {then:.0f} times a second, normally {usual:.0f}")
        beat = max(_n(r, "beat_ms") for r in during)
        if state == "T":
            cause = "follow was paused from outside (a stop signal)"
        elif queued > 0.5 * lasted or (state == "R" and ran < 0.2 * lasted):
            cause = "follow had to wait for a free processor"
        elif ran > 0.5 * lasted:
            cause = f"the follow program itself: it was busy calculating at the step '{step}'"
        elif beat > STALL_S * 1000:
            cause = f"the follow program itself: one of its threads held up all the others, at the step '{step}'"
        elif step == "chip":
            cause = ("the Pi's side of the AI HAT: the chip kept signalling, but the answer did not get through"
                     if answers.get("chip_irqs") else "the AI HAT or its connection: follow was waiting for its answer")
        elif step == "camera":
            cause = ("the camera software: the camera kept signalling, but no picture came through"
                     if answers.get("camera_irqs") else "the camera or its cable: follow was waiting for a picture")
        elif state == "D":
            cause = "a device or the memory card: follow was stuck in the kernel"
        else:
            cause = f"something inside the follow program held it up at the step '{step}'"
        if beat > STALL_S * 1000:
            facts.append("its second thread was held up as well, so the stop after 0.3 s could not work")
            facts.append("threads that were not waiting for a lock: " + (_threads(event) or "none"))
        elif step == "chip" and not beat:
            facts.append("without a flight controller the log cannot tell this from a lock held inside the follow program")
    for name, unit, text in (("disk_busy_ms", 100, "the card was busy {:.0f} % of the time"),
                             ("save_ms", 1, "one save to the card took {:.0f} ms"), ("card_reads", 1, "{:.0f} pieces of the program were read back from the card")):
        most = max(_n(r, name) for r in event)
        if name == "disk_busy_ms":
            most = 100 * most / (1000 * EVERY_S + max(_n(r, "late_ms") for r in event))
        if most > {"disk_busy_ms": 50, "save_ms": 250, "card_reads": 20}[name]:
            facts.append(text.format(min(most, 100) if name == "disk_busy_ms" else most))
    words = ", ".join(dict.fromkeys(w for r in event for w in flags(r["throttled"]).split(", ") if w))
    if words:
        facts.append("the Pi reported: " + words)
    volts = [_n(r, "volts") for r in event if r["volts"]]
    if volts:
        facts.append(f"supply {min(volts):.2f} V at the lowest reading (two a second)")
    temps = [_n(r, "cpu_c") for r in event if r["cpu_c"]]
    if temps:
        facts.append(f"processor {max(temps):.0f} °C")
    return cause, facts


def report(paths: list) -> int:
    """Print every freeze in these logs with its likely cause."""
    if not paths:
        print("Which log?  python3 -m followdrone.blackbox logs/box_....csv")
        return 2
    for path in paths:
        rows = load(path)
        if not rows:
            print(f"{path}: empty")
            continue
        first, final = _n(rows[0], "t"), _n(rows[-1], "t")
        events = freezes(rows)
        print(f"{path}: {final - first:.0f} s, {_n(rows[-1], 'pictures'):.0f} pictures, "
              + (f"{len(events)} freeze{'s' * (len(events) > 1)}" if events else "no freezes"))
        if rows[-1]["step"] != "ended":
            print("The follow program was killed, or crashed," if rows[-1]["state"] in ("gone", "Z") else
                  "The log stops in the middle of the run: the power went, or the logger or the card stopped,",
                  f"at the step '{rows[-1]['step']}'.")
        for event in events:
            cause, facts = explain(event, rows)
            longest = max(max(_n(r, "quiet_ms"), _n(r, "late_ms")) for r in event) / 1000
            print(f"\nAt t = {_n(event[0], 't') - _n(event[0], 'quiet_ms') / 1000:.1f} s for about {longest:.1f} s\n  Likely: {cause}")
            for text in facts:
                print(f"    - {text}")
            for r in event:
                for note in r["note"].split(" | "):
                    if note.startswith(("kernel", "busy")):
                        print(f"    - {note}")
    return 0


if __name__ == "__main__":
    if sys.argv[1:2] == ["--record"]:
        record(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
    else:
        raise SystemExit(report(sys.argv[1:]))
