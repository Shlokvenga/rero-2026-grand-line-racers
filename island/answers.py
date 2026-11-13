"""Reads answers.yaml. DO NOT EDIT (the grader has its own copy)."""


def load(path):
    """Flat 'key: value' file. Numbers become floats, blanks become None."""
    out = {}
    with open(path, encoding="utf-8-sig", errors="replace") as f:
        for line in f:
            line = line.split("#")[0].strip()
            if ":" not in line:
                continue
            key, val = line.split(":", 1)
            val = val.strip().strip("\"'")
            try:
                out[key.strip()] = float(val)
            except ValueError:
                out[key.strip()] = val or None
    return out
