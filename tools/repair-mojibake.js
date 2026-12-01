// One-off: repair comments that were UTF-8 bytes mis-decoded as GBK and then
// re-saved as UTF-8. Repair = re-encode the text as GBK (recovering the
// original bytes) and re-decode those bytes as UTF-8. Only lines that survive
// the round-trip are rewritten, so genuine Chinese stays untouched.
const fs = require('fs');
const path = require('path');

const utf8 = new TextDecoder('utf-8', { fatal: true });
const gbk = new TextDecoder('gbk');

// Build a char -> GBK bytes table by brute force over the codepage.
const gbkBytes = new Map([['20ac', [0x80]]]);
for (let lead = 0x81; lead <= 0xfe; lead++) {
  for (let trail = 0x40; trail <= 0xfe; trail++) {
    if (trail === 0x7f) continue;
    const ch = gbk.decode(Buffer.from([lead, trail]));
    if (ch.length === 1 && ch !== '\uFFFD' && !gbkBytes.has(ch)) {
      gbkBytes.set(ch, [lead, trail]);
    }
  }
}

function repairOnce(text) {
  if (!/[\u4e00-\u9fff]/.test(text)) return null;
  const bytes = [];
  for (const ch of text) {
    const code = ch.codePointAt(0);
    if (code < 0x80) {
      bytes.push(code);
      continue;
    }
    const pair = gbkBytes.get(ch);
    if (!pair) return null;
    bytes.push(...pair);
  }
  try {
    return utf8.decode(Buffer.from(bytes));
  } catch {
    return null;
  }
}

// Some comments were mis-transcoded more than once; run to a fixed point.
function repair(text) {
  let cur = text;
  for (let i = 0; i < 4; i++) {
    const next = repairOnce(cur);
    if (!next || next === cur) break;
    cur = next;
  }
  return cur === text ? null : cur;
}

let files = 0;
let lines = 0;
for (const root of ['HARDWARE', 'USER', 'SYSTEM']) {
  for (const name of fs.readdirSync(root)) {
    const file = path.join(root, name);
    if (!fs.statSync(file).isFile()) continue;
    if (!/\.(c|h)$/i.test(name)) continue;
    if (/^font\.h$/i.test(name)) continue; // font bitmap comments, leave alone

    const raw = fs.readFileSync(file).toString('latin1');
    let touched = 0;
    const out = raw.split('\n').map((latinLine) => {
      const original = Buffer.from(latinLine, 'latin1').toString('utf8');
      if (original.includes('\uFFFD')) return latinLine;
      const fixed = repair(original);
      if (!fixed || fixed === original) return latinLine;
      touched++;
      return Buffer.from(fixed, 'utf8').toString('latin1');
    });
    if (touched) {
      fs.writeFileSync(file, Buffer.from(out.join('\n'), 'latin1'));
      console.log(`${file}: ${touched} lines repaired`);
      files++;
      lines += touched;
    }
  }
}
console.log(`\n${files} files, ${lines} lines repaired`);
