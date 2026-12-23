#!/usr/bin/env python3
"""Build a bootable F64 SD card image (DECISIONS #26).

Payload is a raw F64 binary (or .hex words, 8 hex digits/line).
Output is a card image with the F64IMG1 header at LBA 64 and
payload from LBA 65, ready to dd onto a card (board day) or
convert to the TB SD_FILE hex format with --hex-out.

Validation mirrors the boot ROM: load 8-aligned and >= 0x1000,
entry 4-aligned inside the image, payload non-empty, image ends
at least 64 KiB below the RAM top (--ram-size, default the
256 MiB DDR config; use 65536 for the BRAM bring-up top, where
only a tiny payload at 0x1000 can satisfy the reserve -- in
practice BRAM bring-up expects the no-card fallback or a
payload that fits under 0x10000-0x10000, i.e. none: the ROM
reserve makes SD boot a DDR-config feature, stated honestly).
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "golden"))
from f64_model import make_sd_image, BOOT_IMAGE_LBA  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("payload", help="raw binary or .hex word file")
    ap.add_argument("-o", "--output", default="f64-sd.img")
    ap.add_argument("--load", type=lambda x: int(x, 0),
                    default=0x1000)
    ap.add_argument("--entry", type=lambda x: int(x, 0),
                    default=None)
    ap.add_argument("--ram-size", type=lambda x: int(x, 0),
                    default=256 * 1024 * 1024)
    ap.add_argument("--hex-out", default=None,
                    help="also write TB SD_FILE hex (2 digits/line)")
    args = ap.parse_args(argv)

    data = Path(args.payload).read_bytes()
    if args.payload.endswith(".hex"):
        words = [int(line.strip(), 16)
                 for line in data.decode().splitlines()
                 if line.strip()]
        payload = b"".join(w.to_bytes(4, "little") for w in words)
    else:
        payload = data
    entry = args.load if args.entry is None else args.entry
    errors = []
    if not payload:
        errors.append("payload empty")
    if args.load % 8 or args.load < 0x1000:
        errors.append(f"load {args.load:#x} not 8-aligned/>=0x1000")
    if entry % 4 or not (args.load <= entry
                         < args.load + len(payload)):
        errors.append(f"entry {entry:#x} not 4-aligned in image")
    if args.load + len(payload) > args.ram_size - 64 * 1024:
        errors.append(
            f"image ends {args.load + len(payload):#x}, must be "
            f">=64KiB below RAM top {args.ram_size:#x}")
    if errors:
        print("FAIL: " + "; ".join(errors))
        return 1
    card = make_sd_image(payload, args.load, entry=entry)
    Path(args.output).write_bytes(card)
    if args.hex_out:
        Path(args.hex_out).write_text(
            "".join(f"{b:02x}\n" for b in card))
    print(f"wrote {args.output}: {len(card)} bytes, "
          f"header LBA {BOOT_IMAGE_LBA}, payload {len(payload)} "
          f"bytes load={args.load:#x} entry={entry:#x}")
    print("expected UART: f64 boot\\n<payload output>")
    return 0


if __name__ == "__main__":
    sys.exit(main())
