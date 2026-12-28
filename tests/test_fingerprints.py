#!/usr/bin/env python3
"""Fingerprint & metadata hygiene checks for opendbc/car/byd/fingerprints.py & values.py."""
import ast
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
FP_PY = os.path.join(ROOT, "opendbc/car/byd/fingerprints.py")
IFACE_PY = os.path.join(ROOT, "opendbc/car/byd/interface.py")


def check_dummydata(txt):
  errors = []
  if "DUMMYDATA" in txt:
    errors.append("Placeholder b'DUMMYDATA' found in fingerprints.py (forbidden by comma standard)")
  return errors


def check_duplicate_dict_keys(path, label):
  errors = []
  with open(path, "r", encoding="utf-8", errors="ignore") as f:
    tree = ast.parse(f.read(), filename=path)
  for node in ast.walk(tree):
    if isinstance(node, ast.Dict):
      seen = set()
      for k in node.keys:
        if k is None:
          continue
        ksrc = ast.dump(k)
        if ksrc in seen:
          errors.append(f"Duplicate dict key in {label} (line {getattr(k, 'lineno', '?')})")
        seen.add(ksrc)
  return errors


def check_fingerprints_structure():
  with open(FP_PY, "r", encoding="utf-8", errors="ignore") as f:
    txt = f.read()

  errors = []
  errors.extend(check_dummydata(txt))
  errors.extend(check_duplicate_dict_keys(FP_PY, "fingerprints.py"))
  errors.extend(check_duplicate_dict_keys(IFACE_PY, "interface.py"))

  # Parse FINGERPRINTS dict safely via AST
  tree = ast.parse(txt, filename=FP_PY)
  fp_map = {}  # car_name -> list of sets of (can_id, dlc)
  for node in tree.body:
    if isinstance(node, ast.Assign):
      for t in node.targets:
        if isinstance(t, ast.Name) and t.id == "FINGERPRINTS" and isinstance(node.value, ast.Dict):
          for k, v in zip(node.value.keys, node.value.values):
            cname = k.attr if isinstance(k, ast.Attribute) else getattr(k, "value", str(k))
            fp_list = []
            if isinstance(v, ast.List):
              for elt in v.elts:
                if isinstance(elt, ast.Dict):
                  pairs = set()
                  for ck, cv in zip(elt.keys, elt.values):
                    if isinstance(ck, ast.Constant) and isinstance(cv, ast.Constant):
                      pairs.add((ck.value, cv.value))
                  fp_list.append(pairs)
            fp_map[cname] = fp_list

  print(f"[test_fingerprints.py] Found {len(fp_map)} cars in FINGERPRINTS.")
  # Check empty fingerprint lists & exact duplicate CAN fingerprints across different car entries
  seen_fp_sigs = {}
  for cname, fps in fp_map.items():
    if not fps:
      errors.append(f"Empty fingerprint list for {cname} (silent fingerprint loss is forbidden)")
      continue
    sig = tuple(tuple(sorted(s)) for s in fps)
    if sig in seen_fp_sigs:
      errors.append(f"Duplicate identical CAN fingerprint: {cname} == {seen_fp_sigs[sig]}")
    else:
      seen_fp_sigs[sig] = cname

  # Check cross-platform collision between QIN (0xEA/0xEB) and non-QIN cars
  qin_cars = {c: fps for c, fps in fp_map.items() if "QIN_PLUS" in c}
  other_cars = {c: fps for c, fps in fp_map.items() if "QIN_PLUS" not in c}
  for qc, qfps in qin_cars.items():
    for oc, ofps in other_cars.items():
      for qi, qset in enumerate(qfps):
        for oi, oset in enumerate(ofps):
          if qset and oset and (qset.issubset(oset) or oset.issubset(qset)):
            errors.append(f"Cross-platform fingerprint subset collision: {qc}[{qi}] <-> {oc}[{oi}]")

  return errors


def main():
  errs = check_fingerprints_structure()
  if errs:
    print(f"FAIL ({len(errs)} issues found):")
    for e in errs:
      print(f"  - {e}")
    return 1
  print("PASS: No DUMMYDATA, duplicate keys, duplicate fingerprints, or QIN cross-platform collisions.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
