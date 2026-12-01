// One-off: normalise legacy GBK comment lines to UTF-8.
// A line that is already valid UTF-8 is kept byte-for-byte; otherwise it is
// decoded as GBK. Code identifiers are ASCII, so only comments change.
const fs = require('fs');
const path = require('path');

const utf8 = new TextDecoder('utf-8', { fatal: true });
const gbk = new TextDecoder('gbk');

function convert(file) {
  const buf = fs.readFileSync(file);
  const raw = buf.toString('latin1');
  const lines = raw.split('\n');
  let changed = 0;
  let failed = 0;
  const out = lines.map((line) => {
    const bytes = Buffer.from(line, 'latin1');
    try {
      utf8.decode(bytes);
      return line;
    } catch {
      try {
        const fixed = gbk.decode(bytes);
        changed++;
        return Buffer.from(fixed, 'utf8').toString('latin1');
      } catch {
        failed++;
        console.error('  ! could not decode', file);
        return line;
      }
    }
  });
  if (changed || failed) {
    fs.writeFileSync(file, Buffer.from(out.join('\n'), 'latin1'));
    console.log(`${path.relative('.', file)}: ${changed} lines converted${failed ? `, ${failed} failed` : ''}`);
  }
  return { changed, failed };
}

const roots = ['HARDWARE', 'USER', 'SYSTEM', 'CORE'];
let total = 0;
let failures = 0;
for (const root of roots) {
  for (const name of fs.readdirSync(root)) {
    const p = path.join(root, name);
    if (!fs.statSync(p).isFile()) continue;
    if (!/\.(c|h)$/i.test(name)) continue;
    const r = convert(p);
    total += r.changed;
    failures += r.failed;
  }
}
console.log(`\ntotal lines converted: ${total}, failures: ${failures}`);
process.exit(failures ? 1 : 0);
