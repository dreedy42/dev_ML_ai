import pytest

from followdrone.radar_ld2450 import FrameReader, RadarTarget, parse_frame

# Example frame from the Hi-Link LD2450 manual: one target at x = -782 mm, y = 1713 mm,
# speed -16 cm/s, resolution 320 mm.
EXAMPLE = bytes.fromhex("AAFF0300" "0E03B18610004001" + "00" * 16 + "55CC")


def test_manual_example():
    assert parse_frame(EXAMPLE) == [RadarTarget(-782, 1713, -16, 320)]


def test_empty_frame_has_no_targets():
    assert parse_frame(bytes.fromhex("AAFF0300" + "00" * 24 + "55CC")) == []


def test_rejects_a_bad_frame():
    with pytest.raises(ValueError):
        parse_frame(b"\x00" * 30)


def test_reader_handles_split_reads_and_garbage():
    stream = b"\x12\x34" + EXAMPLE + b"\xAA\xFF" + EXAMPLE + EXAMPLE[:11]
    reader = FrameReader()
    frames = []
    for i in range(0, len(stream), 7):                 # arrives in awkward 7-byte pieces
        frames.extend(reader.feed(stream[i:i + 7]))
    assert len(frames) == 2
    frames.extend(reader.feed(EXAMPLE[11:]))           # the rest of the third frame arrives
    assert len(frames) == 3
    assert all(f == [RadarTarget(-782, 1713, -16, 320)] for f in frames)
