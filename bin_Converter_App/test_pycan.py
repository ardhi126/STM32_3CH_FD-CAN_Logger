"""Round-trip check: parse CANLOG .BIN directly and compare with what
python-can's ASCReader sees in the .asc produced by canlog2csv."""
import struct
import sys

import can
from can.io.asc import ASCReader

REC = 80
COMPACT_HEADERS = {
    b"CANLOGV2": b"CANLOGV2" + struct.pack("<HHI", 2, 16, 0),
    b"CANLOGV3": b"CANLOGV3" + struct.pack("<HHI", 3, 16, 0),
}


def read_bin(path):
    out = []
    with open(path, "rb") as f:
        raw = f.read()
    ts0 = None
    compact_version = None
    magic = raw[:8]
    if magic in COMPACT_HEADERS:
        assert raw[:16] == COMPACT_HEADERS[magic], "invalid compact capture header"
        compact_version = int(magic[-1:])
        pos = 16
        records = []
        while pos < len(raw):
            assert len(raw) - pos >= 16, f"short compact record header at {pos}"
            ts, rid, dlc, bus, brs, flags = struct.unpack_from("<QIBBBB", raw, pos)
            rtr = flags & 1 if compact_version == 3 else flags
            fd_status = bool(flags & 2) if compact_version == 3 else None
            payload_len = 0 if rtr else dlc
            assert dlc <= 64, f"invalid DLC {dlc} at {pos}"
            assert len(raw) - pos >= 16 + payload_len, f"short payload at {pos}"
            data = raw[pos + 16:pos + 16 + payload_len]
            records.append((ts, rid, dlc, bus, brs, data, rtr, fd_status))
            pos += 16 + payload_len
    else:
        assert len(raw) % REC == 0, "legacy file has a trailing partial record"
        records = []
        for pos in range(0, len(raw), REC):
            ts, rid, dlc, bus = struct.unpack_from("<QIBB", raw, pos)
            brs = raw[pos + 14]
            data = raw[pos + 15:pos + 15 + dlc]
            rtr = raw[pos + 79]
            records.append((ts, rid, dlc, bus, brs, data, rtr, None))

    for ts, rid, dlc, bus, brs, data, rtr, fd_status in records:
        if fd_status is False and not rtr and dlc > 8:
            dlc = 8
            data = data[:8]
        if ts0 is None:
            ts0 = ts
        delta = max(0, ts - ts0)
        out.append(
            dict(
                ts=delta / 1e6,
                raw_ts=ts,
                id=rid & (0x1FFFFFFF if ((rid >> 31) & 1) or rid > 0x7FF else 0x7FF),
                ext=bool((rid >> 31) & 1) or rid > 0x7FF,
                dlc=min(dlc, 64),
                bus=bus,
                brs=bool(brs),
                fd_status=fd_status,
                data=data,
                rtr=bool(rtr),
            )
        )
    return out


def main(bin_path, asc_path, raw_time=False, fd_mode=False, brs_mode=False):
    exp = read_bin(bin_path)
    got = []
    with ASCReader(asc_path) as log:  # defaults are what other tools see
        for m in log:
            got.append(m)

    assert len(got) == len(exp), f"count {len(got)} != {len(exp)}"
    for i, (e, g) in enumerate(zip(exp, got)):
        want_time = (e["raw_ts"] if raw_time else e["ts"] * 1e6) / 1e6
        assert abs(g.timestamp - want_time) < 5e-7, (
            f"#{i} time {g.timestamp} != {want_time}")
        assert g.channel + 1 == e["bus"], f"#{i} channel {g.channel} != bus {e['bus']}"
        assert g.arbitration_id == e["id"], f"#{i} id {g.arbitration_id:#x} != {e['id']:#x}"
        assert g.is_extended_id == e["ext"], f"#{i} ext {g.is_extended_id} != {e['ext']}"
        assert g.is_remote_frame == e["rtr"], f"#{i} rtr {g.is_remote_frame} != {e['rtr']}"
        is_fd = (not e["rtr"]) and e["dlc"] > 0 and (
            fd_mode or (e["fd_status"] if e["fd_status"] is not None
                        else e["dlc"] > 8 or e["brs"]))
        if e["rtr"]:
            assert g.dlc == 0, f"#{i} rtr dlc {g.dlc} (written as 0 on purpose)"
        else:
            assert not g.is_error_frame, f"#{i} error frame"
            assert g.is_fd == is_fd, f"#{i} is_fd {g.is_fd} != {is_fd}"
            if is_fd:
                want_brs = True if brs_mode else e["brs"]
                assert g.bitrate_switch == want_brs, (
                    f"#{i} brs {g.bitrate_switch} != {want_brs}")
            assert g.dlc == e["dlc"], f"#{i} dlc {g.dlc} != {e['dlc']}"
            assert bytes(g.data) == e["data"], f"#{i} data mismatch"
    kinds = sum(1 for e in exp if (not e["rtr"]) and e["dlc"] > 0
                and (fd_mode or (e["fd_status"] if e["fd_status"] is not None
                                 else e["dlc"] > 8 or e["brs"])))
    print(f"OK: {len(got)} frames read back by python-can {can.__version__} "
          f"({kinds} FD, {len(got) - kinds} classic/RTR) match {bin_path}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2],
         raw_time="--raw-time" in sys.argv,
         fd_mode="--fd" in sys.argv,
         brs_mode="--brs" in sys.argv)
