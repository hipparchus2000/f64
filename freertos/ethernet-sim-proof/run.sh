#!/bin/bash
# Full F64 Ethernet/IP simulation proof: build firmware, build
# harness, run the two-device proof, rerun it and require
# byte-identical evidence (determinism), verify the pcap with an
# independent reader, and record hashes.
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$HOME/.cargo/bin:$PATH"

./build.sh
( cd harness && cargo build --release )

timeout 600 harness/target/release/f64-ethernet-sim-proof --out evidence
timeout 600 harness/target/release/f64-ethernet-sim-proof --out evidence/rerun

for f in wire.pcap transcript.txt results.txt; do
  if ! cmp -s "evidence/$f" "evidence/rerun/$f"; then
    echo "DETERMINISM FAILURE: evidence/$f differs on rerun" >&2
    exit 1
  fi
done
echo "determinism: pcap + transcript + results byte-identical on rerun"

python3 tools/verify_pcap.py evidence/wire.pcap

{
  echo "# F64 Ethernet/IP simulation proof evidence hashes (sha256)"
  echo "# Rerun in evidence/rerun/ is byte-identical (checked by run.sh)."
  sha256sum build/master-f64.bin build/listener-f64.bin \
            evidence/wire.pcap evidence/transcript.txt evidence/results.txt \
            evidence/repro-mac-hi-bug/wire.pcap \
            evidence/repro-mac-hi-bug/transcript.txt \
            evidence/repro-mac-hi-bug/results.txt
} > evidence/hashes.txt
cat evidence/hashes.txt
