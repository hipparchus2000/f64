#!/usr/bin/env python3
"""Independent structural check of evidence/wire.pcap.

Parses the pcap the harness wrote (linktype Ethernet, frames include
FCS as on the wire), verifies timestamps are monotonic, counts
protocols, and checks FCS / IP-header checksums.  This is a second,
independent reader of the evidence artefact -- not the harness
grading its own homework.  Simulation evidence only.
"""
import binascii
import struct
import sys
from collections import Counter

path = sys.argv[1] if len(sys.argv) > 1 else "evidence/wire.pcap"
data = open(path, "rb").read()
magic, vmaj, vmin, _tz, _sig, snaplen, network = struct.unpack_from("<IHHIIII", data, 0)
assert magic == 0xA1B2C3D4, hex(magic)
assert (vmaj, vmin) == (2, 4) and network == 1, (vmaj, vmin, network)

off = 24
frames = []
while off < len(data):
    ts_sec, ts_usec, incl, orig = struct.unpack_from("<IIII", data, off)
    off += 16
    frame = data[off:off + incl]
    assert len(frame) == incl == orig
    off += incl
    frames.append((ts_sec * 1_000_000 + ts_usec, frame))
assert off == len(data)

assert all(frames[i][0] <= frames[i + 1][0] for i in range(len(frames) - 1)), \
    "timestamps not monotonic"

proto = Counter()
fcs_ok = fcs_bad = ip_csum_ok = ip_csum_bad = 0
tcp_flags = Counter()
udp_payloads = Counter()
for _ts, wire in frames:
    if len(wire) >= 64:
        fcs = int.from_bytes(wire[-4:], "little")
        if fcs == binascii.crc32(wire[:-4]) & 0xFFFFFFFF:
            fcs_ok += 1
        else:
            fcs_bad += 1
    else:
        fcs_bad += 1  # runt fault frame
    f = wire[:-4]
    if len(f) < 14:
        proto["runt"] += 1
        continue
    etype = struct.unpack_from(">H", f, 12)[0]
    if etype == 0x0806 and len(f) >= 42:
        op = struct.unpack_from(">H", f, 20)[0]
        proto[f"ARP-{op}"] += 1
    elif etype == 0x0800 and len(f) >= 34:
        ihl = (f[14] & 0x0F) * 4
        total = struct.unpack_from(">H", f, 16)[0]
        # IP header checksum (skip the deliberately corrupted fault
        # frame and the zeroed oversize frame: count, don't assert)
        hdr = f[14:14 + ihl]
        s = sum(struct.unpack(">%dH" % (len(hdr) // 2), hdr))
        while s >> 16:
            s = (s & 0xFFFF) + (s >> 16)
        if s == 0xFFFF:
            ip_csum_ok += 1
        else:
            ip_csum_bad += 1
        p = f[14 + ihl:14 + total]
        if f[23] == 1 and p:
            proto[f"ICMP-{p[0]}"] += 1
        elif f[23] == 17 and len(p) >= 8:
            proto["UDP"] += 1
            udp_payloads[len(p) - 8] += 1
        elif f[23] == 6 and len(p) >= 20:
            proto["TCP"] += 1
            fl = p[13]
            if fl & 0x02 and not fl & 0x10:
                tcp_flags["SYN"] += 1
            if fl & 0x02 and fl & 0x10:
                tcp_flags["SYN-ACK"] += 1
            if fl & 0x01:
                tcp_flags["FIN"] += 1
        else:
            proto[f"IPv4-{f[23]}"] += 1
    else:
        proto[f"ethertype-{etype:#06x}"] += 1

print(f"pcap {path}: {len(frames)} frames, "
      f"t {frames[0][0]}..{frames[-1][0]} us simulated")
print("protocols:", dict(sorted(proto.items())))
print("tcp flags:", dict(sorted(tcp_flags.items())))
print("udp payload sizes:", dict(sorted(udp_payloads.items())))
print(f"FCS ok={fcs_ok} bad={fcs_bad} (bad = bad-FCS + runt fault frames)")
print(f"IP header checksum ok={ip_csum_ok} bad={ip_csum_bad} "
      "(bad = IP-checksum fault frame + zeroed oversize frame)")

assert proto["ARP-1"] >= 1 and proto["ARP-2"] >= 1
assert proto["ICMP-8"] >= 3 and proto["ICMP-0"] >= 3
assert udp_payloads[1472] >= 1 and udp_payloads[1] >= 1
assert tcp_flags["SYN"] >= 4 and tcp_flags["SYN-ACK"] >= 4 and tcp_flags["FIN"] >= 8
assert fcs_bad == 2, fcs_bad
assert ip_csum_bad == 2, ip_csum_bad
print("verify_pcap: OK")
