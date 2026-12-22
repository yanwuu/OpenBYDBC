#!/usr/bin/env python3
"""Cross-check CAN messages and signals referenced in opendbc/car/byd against opendbc/dbc/*.dbc."""
import ast
import glob
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DBC_DIR = os.path.join(ROOT, "opendbc/dbc")
BYD_DIR = os.path.join(ROOT, "opendbc/car/byd")


def parse_dbc(path):
  msgs = {}
  cur_msg = None
  with open(path, "r", encoding="utf-8", errors="ignore") as f:
    for line in f:
      m_bo = re.match(r"^\s*BO_\s+(\d+)\s+(\w+)\s*:", line)
      if m_bo:
        cur_msg = m_bo.group(2)
        msgs.setdefault(cur_msg, set())
        continue
      m_sg = re.match(r"^\s+SG_\s+(\w+)\s*:", line)
      if m_sg and cur_msg:
        msgs[cur_msg].add(m_sg.group(1))
  return msgs


def collect_referenced_messages_and_signals():
  """Extract make_can_msg("MSG", ...) and cp.vl["MSG"]["SIG"] references via AST."""
  refs = {}  # msg -> set(signals)
  for fname in ("bydcan.py", "carstate.py"):
    fpath = os.path.join(BYD_DIR, fname)
    with open(fpath, "r", encoding="utf-8", errors="ignore") as f:
      tree = ast.parse(f.read(), filename=fpath)

    for node in ast.walk(tree):
      # packer.make_can_msg("MSG_NAME", ...)
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "make_can_msg":
        if node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
          refs.setdefault(node.args[0].value, set())

      # cp.vl["MSG"]["SIG"] or cp_cam.vl["MSG"]["SIG"]
      if isinstance(node, ast.Subscript) and isinstance(node.value, ast.Subscript):
        inner = node.value
        if (
          isinstance(inner.value, ast.Attribute)
          and inner.value.attr in ("vl", "vl_all")
          and isinstance(inner.slice, ast.Constant)
          and isinstance(inner.slice.value, str)
          and isinstance(node.slice, ast.Constant)
          and isinstance(node.slice.value, str)
        ):
          refs.setdefault(inner.slice.value, set()).add(node.slice.value)
  return refs


def main():
  dbc_files = sorted(glob.glob(os.path.join(DBC_DIR, "*.dbc")))
  all_msgs = {}
  print(f"[test_dbc_signals.py] Loaded {len(dbc_files)} production DBC files:")
  for p in dbc_files:
    m = parse_dbc(p)
    print(f"  - {os.path.basename(p)}: {len(m)} messages")
    for k, v in m.items():
      all_msgs.setdefault(k, set()).update(v)

  refs = collect_referenced_messages_and_signals()
  missing_msgs = []
  missing_sigs = []
  for msg, sigs in sorted(refs.items()):
    if msg not in all_msgs:
      missing_msgs.append(msg)
    else:
      for s in sorted(sigs):
        if s not in all_msgs[msg]:
          missing_sigs.append(f"{msg}.{s}")

  print(f"Checked {len(refs)} referenced CAN messages across carstate.py & bydcan.py.")
  if missing_msgs or missing_sigs:
    print(f"FAIL: {len(missing_msgs)} missing messages, {len(missing_sigs)} missing signals:")
    for m in missing_msgs:
      print(f"  - Missing MSG in opendbc/dbc/: {m}")
    for s in missing_sigs:
      print(f"  - Missing SIG in opendbc/dbc/: {s}")
    return 1
  print("PASS: All referenced messages and signals exist in opendbc/dbc/.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
