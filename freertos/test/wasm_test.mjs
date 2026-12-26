// Run the FreeRTOS/F64 image in the browser-simulator WASM emulator
// under Node: same image, same checks as the native run.
// Usage: node test/wasm_test.mjs [path-to-f64_browser_sim.wasm] [path-to-bin]
import { readFileSync } from 'node:fs';

const wasmPath = process.argv[2] || '../f64-browser-sim/web/f64_browser_sim.wasm';
const binPath = process.argv[3] || 'build/freertos-f64.bin';
const wasm = readFileSync(wasmPath);
const bin = readFileSync(binPath);
const { instance } = await WebAssembly.instantiate(wasm, {});
const e = instance.exports;

e.sim_init(256);
const ptr = e.sim_alloc(bin.length);
new Uint8Array(e.memory.buffer, ptr, bin.length).set(bin);
e.sim_load(ptr, bin.length, 0x100000);
for (const ch of 'DIR\rTASKS\rECHO wasm-ok\r') e.sim_uart_in(ch.charCodeAt(0));

let out = '';
const t0 = Date.now();
for (let chunk = 0; chunk < 200; chunk++) {
  const r = e.sim_run(2_000_000);
  const len = e.sim_uart_len();
  if (len) {
    out += Buffer.from(new Uint8Array(e.memory.buffer, e.sim_uart_ptr(), len)).toString();
    e.sim_uart_consume();
  }
  if (out.includes('wasm-ok') && out.includes('ALL TESTS PASSED')) break;
  if (r !== 0) { console.log('sim_run returned', r); break; }
}
const secs = (Date.now() - t0) / 1000;
console.log(out);
console.log(`[wasm] instret=${e.sim_instret()} traps=${e.sim_traps()} ` +
            `elapsed=${secs.toFixed(2)}s MIPS=${(e.sim_instret() / secs / 1e6).toFixed(1)}`);
const pass = (out.match(/^PASS /gm) || []).length;
const fail = (out.match(/^FAIL /gm) || []).length;
console.log(`[wasm] PASS=${pass} FAIL=${fail}`);
if (!out.includes('ALL TESTS PASSED') || fail !== 0 || !out.includes('wasm-ok')) {
  process.exit(1);
}
