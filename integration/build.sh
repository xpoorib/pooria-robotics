#!/usr/bin/env bash
# Build an isolated patched copy of a POORIA source checkout with optional
# in-process RoboticsNative functions (leaving the upstream checkout intact).
# Pattern matches xpoorib/pooria-db/integration/build.sh.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
src="${1:?usage: integration/build.sh /path/to/pooria-language}"
src="$(cd "$src" && pwd)"
out="$root/build/por-robotics-src"

[[ -f "$src/src/natives.c" && -f "$src/tools/embed.py" ]] || {
  echo "not a POORIA source checkout: $src" >&2
  exit 1
}

rm -rf "$out"
mkdir -p "$out"
tar -C "$src" --exclude=.git --exclude=por --exclude=node_modules \
    --exclude='tests/unit' --exclude='tests/pkg' --exclude='fuzz/pfuzz' -cf - . | tar -C "$out" -xf -

cp "$root/integration/natives_robotics.c" "$out/src/robotics_native.inc"
cp "$root/integration/lib/RoboticsNative.pooria" "$out/lib/RoboticsNative.pooria"

python3 - "$out" <<'PY'
from pathlib import Path
import sys

out = Path(sys.argv[1])
p = out / "src" / "natives.c"
s = p.read_text()
anchor = "static const NativeEntry TABLE[] = {"
if s.count(anchor) != 1:
    raise SystemExit("unsupported POORIA native registry layout")
entries = (
    '#include "robotics_native.inc"\n\n'
    + anchor + "\n"
    '  {"rob_serial_open", n_rob_serial_open, 2},\n'
    '  {"rob_serial_write", n_rob_serial_write, 2},\n'
    '  {"rob_serial_read", n_rob_serial_read, 3},\n'
    '  {"rob_serial_close", n_rob_serial_close, 1},\n'
    '  {"rob_tcp_send_hex", n_rob_tcp_send_hex, 2},\n'
    '  {"rob_tcp_recv_hex", n_rob_tcp_recv_hex, 3},\n'
    '  {"rob_discover_serial", n_rob_discover_serial, 0},\n'
)
p.write_text(s.replace(anchor, entries))

vm_p = out / "src" / "vm.c"
vm_s = vm_p.read_text()
vm_anchor = "void vm_destroy(VM *vm) {\n  if (!vm) return;"
if vm_s.count(vm_anchor) != 1:
    raise SystemExit("unsupported POORIA VM lifecycle layout")
vm_p.write_text(
    vm_s.replace(vm_anchor, "extern void por_rob_close_all(void);\n" + vm_anchor + "\n  por_rob_close_all();")
)
PY

make -C "$out" por
mkdir -p "$root/build"
cp "$out/por" "$root/build/por-robotics"
printf 'Built custom POORIA Robotics runtime: %s/build/por-robotics\n' "$root"
