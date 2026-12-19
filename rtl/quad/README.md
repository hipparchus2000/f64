# rtl/quad — P4 quad target
Four cores, ONE shared inference accelerator behind round-robin arbiter
(f64_quad_arbiter.vhd, TB + --synth pass) per DECISIONS #31.
Sequencing: arbiter → 2-core coherence proof → replicate to four →
SMP/IPI/TLB shootdown → LenaOS threading. Shape decision (1 OOO+3 little
vs symmetric) still Jeff's.
