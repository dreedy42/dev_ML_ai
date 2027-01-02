"""The flight logger: it has to name the right cause, and it must never cost the follow program anything."""
import csv
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

from followdrone import blackbox
from followdrone.blackbox import EVERY_S, FIELDS, explain, flags, freezes, load, report

ROOT = Path(__file__).resolve().parents[1]
linux = pytest.mark.skipif(not sys.platform.startswith("linux"), reason="the logger only runs on Linux")


# ---- reading a log

def rows(freeze=(), seconds=2.0, **during):
    """A healthy log with a freeze of 1.5 s in the middle. during: what the columns say in the freeze."""
    usual = dict.fromkeys(FIELDS, "") | dict(late_ms="0", starved_ms="0", step="chip", quiet_ms="20", state="S", ran_ms="40",
                                             queued_ms="0", chip_irqs="6", camera_irqs="3", throttled="0x0")
    out, t = [], 100.0
    for k in range(int(seconds / EVERY_S)):
        t += EVERY_S
        out.append(usual | {"t": f"{t:.3f}", "pictures": str(3 * k + 3)})
    for k in range(3, 16):
        t += EVERY_S
        out.append(usual | {"t": f"{t:.3f}", "pictures": out[19]["pictures"], "quiet_ms": str(100 * k), "ran_ms": "0"} | during)
    for k in range(int(seconds / EVERY_S)):
        t += EVERY_S
        out.append(usual | {"t": f"{t:.3f}", "pictures": str(3 * k + 90)})
    return out


@pytest.mark.parametrize("during, words", [
    (dict(step="chip", chip_irqs="0"), "the AI HAT or its connection"),
    (dict(step="chip"), "the Pi's side of the AI HAT"),
    (dict(step="chip", state="R", ran_ms="100"), "the follow program itself"),
    (dict(step="chip", chip_irqs="0", beat_ms="900"), "one of its threads held up all the others"),
    (dict(step="chip", chip_irqs="0", wchan="futex_do_wait", beat_ms="30"), "the AI HAT or its connection"),
    (dict(step="camera", state="T"), "paused from outside"),
    (dict(step="camera", state="R", camera_irqs="0"), "wait for a free processor"),
    (dict(step="camera", camera_irqs="0"), "the camera or its cable"),
    (dict(step="camera"), "the camera software"),
    (dict(step="save", state="D", wchan="folio_wait_bit"), "stuck in the kernel"),
    (dict(step="steer", state="R", queued_ms="95"), "wait for a free processor"),
])
def test_each_kind_of_freeze_gets_its_own_cause(during, words):
    log = rows(**during)
    events = freezes(log)
    assert len(events) == 1
    assert words in explain(events[0], log)[0]


@pytest.mark.parametrize("starved, words", [("3", "the whole Pi stood still"), ("2100", "processor was completely taken")])
def test_a_gap_in_the_logger_itself_points_at_the_whole_pi(starved, words):
    log = rows()[:20]
    log.append(log[-1] | {"t": "104.400", "late_ms": "2300", "starved_ms": starved, "quiet_ms": "10"})
    events = freezes(log)
    assert len(events) == 1
    assert words in explain(events[0], log)[0]


def test_waiting_for_a_processor_shows_up_one_row_late():
    log = rows(step="camera", camera_irqs="0")
    log[33]["queued_ms"] = "1400"           # the kernel adds it up when the waiting is over
    assert "wait for a free processor" in explain(freezes(log)[0], log)[0]


def test_a_logger_held_up_alone_is_not_a_freeze():
    log = rows()[:20]
    log.append(log[-1] | {"t": "104.400", "late_ms": "2300", "pictures": "129"})
    assert freezes(log) == []


def test_a_healthy_log_has_no_freezes():
    assert freezes(rows()[:20]) == []


def test_the_throttling_number_in_words():
    assert flags("0x50005") == "low voltage now, slowed down now, low voltage earlier, slowed down earlier"
    assert flags("0x0") == flags("") == ""


def test_a_log_cut_off_by_a_power_loss_can_still_be_read(tmp_path, capsys):
    path = tmp_path / "box_x.csv"
    with path.open("w", newline="") as f:
        out = csv.DictWriter(f, FIELDS)
        out.writeheader()
        out.writerows(rows())
        f.write("105.1,0,0,chi\0\0\0\0")
    assert len(load(path)) == len(rows())
    assert report([path]) == 0
    assert "1 freeze" in (said := capsys.readouterr().out) and "stops in the middle" in said


# ---- the logger at work

@pytest.fixture
def box(tmp_path):
    """A logger that follows a program of our own, so that it can be frozen and killed."""
    code = ("import sys, time; from followdrone import blackbox as b\n"
            f"box = b.Box({str(tmp_path)!r}); print(box.child.pid, flush=True)\n"
            "for n in range(1, 40):\n"
            "    b.mark(b.CAMERA); time.sleep(0.02); b.mark(b.CHIP)\n"
            "    if n == 30: print('frozen', flush=True); time.sleep(float(sys.argv[1]))\n"
            "    b.handled(n)\n"
            "box.close()\n")
    started = []

    def start(freeze_s):
        p = subprocess.Popen([sys.executable, "-c", code, str(freeze_s)], cwd=ROOT, stdout=subprocess.PIPE, text=True)
        started.append(p)
        return p, int(p.stdout.readline())

    yield start
    for p in started:
        p.kill()
        p.wait()


def gone(pid, within_s=5.0):
    end = time.monotonic() + within_s
    while time.monotonic() < end:
        try:
            if Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z":
                return True
        except OSError:
            return True
        time.sleep(0.02)
    return False


@linux
def test_it_catches_a_real_freeze_and_stops_with_the_program(box, tmp_path):
    p, logger = box(0.8)
    assert p.wait(20) == 0 and gone(logger)
    log = load(next(tmp_path.glob("box_*.csv")))
    events = freezes(log)
    assert len(events) == 1 and log[-1]["step"] == "ended"
    assert "AI HAT" in explain(events[0], log)[0]
    assert any("threads: " in r["note"] for r in events[0])


@linux
def test_it_saves_the_end_when_the_program_is_killed(box, tmp_path):
    p, logger = box(30)
    p.stdout.readline()
    time.sleep(0.6)
    p.kill()
    assert gone(logger)
    log = load(next(tmp_path.glob("box_*.csv")))
    assert len(freezes(log)) == 1 and log[-1]["step"] == "chip"


@linux
def test_a_dead_logger_does_not_disturb_the_program(box):
    p, logger = box(0.3)
    os.kill(logger, signal.SIGKILL)
    assert p.wait(20) == 0


@linux
def test_a_folder_that_cannot_be_written_only_ends_the_logger(tmp_path, monkeypatch):
    (tmp_path / "file").write_text("")
    box = blackbox.Box(str(tmp_path / "file" / "logs"))
    assert box.error == ""
    blackbox.mark(blackbox.CHIP)
    box.close()
    assert box.child.wait(10) == 0


def test_without_shared_memory_the_run_goes_on(monkeypatch):
    def refuse(*_):
        raise OSError("no")
    monkeypatch.setattr(os, "memfd_create", refuse, raising=False)
    monkeypatch.setattr(os, "MFD_CLOEXEC", 1, raising=False)
    box = blackbox.Box("logs")
    assert "no" in box.error
    blackbox.mark(blackbox.CHIP)
    blackbox.handled(1)
    box.close()


@linux
def test_old_logs_are_deleted_before_they_fill_the_card(tmp_path, monkeypatch):
    for k in range(6):
        path = tmp_path / f"box_2026010{k}_000000.csv"
        path.write_bytes(b"x" * 1000)
        os.utime(path, (k, k))
    other = tmp_path / "run_20260101_000000.csv"
    other.write_bytes(b"x" * 9000)
    monkeypatch.setattr(blackbox, "MAX_ALL", 4000)
    monkeypatch.setattr(blackbox, "MAX_FILE", 1000)
    monkeypatch.setattr(blackbox, "MIN_FREE", 0)
    monkeypatch.setattr(blackbox, "SAVE_S", 0.05)
    writer = blackbox.Writer(str(tmp_path))
    for _ in range(3):
        writer.put("a line\r\n")
        time.sleep(0.1)
    writer.close()
    assert sorted(p.name for p in tmp_path.glob("box_2026*")) == [f"box_2026010{k}_000000.csv" for k in (3, 4, 5)]
    assert other.exists()


@linux
def test_a_nearly_full_card_is_left_alone_and_nothing_is_lost_when_there_is_room_again(tmp_path, monkeypatch):
    monkeypatch.setattr(blackbox, "MIN_FREE", 1 << 62)
    monkeypatch.setattr(blackbox, "SAVE_S", 0.02)
    writer = blackbox.Writer(str(tmp_path / "logs"))        # a folder that is not there yet
    writer.put("first\r\n")
    time.sleep(0.2)
    assert not list(tmp_path.glob("logs/box_*"))
    monkeypatch.setattr(blackbox, "MIN_FREE", 0)
    writer.put("second\r\n")
    writer.close()
    assert next(tmp_path.glob("logs/box_*")).read_text().splitlines()[1:] == ["first", "second"]


def test_the_firmware_message_is_short_enough_to_leave_other_threads_running(monkeypatch):
    fcntl = pytest.importorskip("fcntl")
    asked = []

    def answer(fd, request, message, mutate):
        asked.append((request, len(message)))
        message[24:] = b"EXT5V_V volt(24)=5.10V\0".ljust(len(message) - 24, b"\0")
    monkeypatch.setattr(fcntl, "ioctl", answer)
    assert blackbox.Firmware().ask("pmic_read_adc EXT5V_V") == "EXT5V_V volt(24)=5.10V"
    assert asked[0][1] <= 1024
