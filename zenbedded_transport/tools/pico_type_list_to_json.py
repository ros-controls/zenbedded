#!/usr/bin/env python3

# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Convert a pico-ROS generated type list into the Zenbedded IDL JSON model.

pico-ROS (Pico-ROS/Pico-ROS-software) ships examples/example_types.h, an
X-macro list produced from rosidl type descriptions. This adapter lets you pick
any of those types and feed them to generate_idl_codecs.py.

The same JSON shape can be produced directly from rosidl type-description JSON;
this adapter simply reuses the already-resolved pico-ROS list.

Usage:
  pico_type_list_to_json.py --pico-types example_types.h
      --select Imu,Twist,JointState --out idl_types.json

Type names may be short ("Imu") or fully qualified ("sensor_msgs/msg/Imu").
Nested dependencies are pulled in automatically.
"""

import argparse
import json
import re
import sys

PRIMITIVE_MAP = {
    "bool": "bool",
    "char": "char",
    "byte": "byte",
    "int8_t": "int8",
    "uint8_t": "uint8",
    "int16_t": "int16",
    "uint16_t": "uint16",
    "int32_t": "int32",
    "uint32_t": "uint32",
    "int64_t": "int64",
    "uint64_t": "uint64",
    "float": "float32",
    "double": "float64",
    "rstring": "string",
}


def strip_continuations(text):
    return text.replace("\\\n", " ")


def split_top_level(block):
    parts = []
    depth = 0
    current = []
    for char in block:
        if char == "(":
            depth += 1
        elif char == ")":
            depth -= 1
        if char == "," and depth == 0:
            parts.append("".join(current).strip())
            current = []
        else:
            current.append(char)
    parts.append("".join(current).strip())
    return parts


def parse_entries(entries_text):
    fields = []
    pattern = re.compile(r"(FIELD|ARRAY|SEQUENCE)\(([^,]+),\s*([^,)]+)(?:,\s*([^)]+))?\)")
    for match in pattern.finditer(entries_text):
        kind, ftype, name, extra = match.groups()
        ftype = ftype.strip()
        name = name.strip()
        field = {"name": name, "type": ftype}
        if kind == "ARRAY":
            if extra is None:
                raise ValueError(f"ARRAY {name} missing size")
            field["array"] = int(extra.strip())
        elif kind == "SEQUENCE":
            field["sequence"] = True
        fields.append(field)
    return fields


def parse_pico_types(path):
    with open(path) as handle:
        text = strip_continuations(handle.read())

    types = []
    index = 0
    while True:
        start = text.find("CTYPE(", index)
        if start < 0:
            break
        paren = text.index("(", start)
        depth = 0
        end = None
        for pos in range(paren, len(text)):
            if text[pos] == "(":
                depth += 1
            elif text[pos] == ")":
                depth -= 1
                if depth == 0:
                    end = pos
                    break
        if end is None:
            raise ValueError("unbalanced CTYPE() in pico type list")
        body_start = paren + 1
        parts = split_top_level(text[body_start:end])
        index = end + 1

        if len(parts) < 3:
            continue
        ident = parts[0]
        dds_raw = parts[1].strip().strip('"')
        hash_raw = parts[2].strip().strip('"')
        fields_text = " ".join(parts[3:])

        canonical = dds_raw.replace("::dds_::", "/").replace("::", "/").rstrip("_")
        dds_type = dds_raw if dds_raw.endswith("_") else dds_raw + "_"
        rihs = hash_raw if hash_raw.startswith("RIHS01_") else "RIHS01_" + hash_raw
        types.append(
            {
                "ident": ident,
                "name": canonical,
                "dds_type": dds_type,
                "rihs_hash": rihs,
                "fields_raw": fields_text,
            }
        )
    return types


def resolve_field_type(ftype, by_ident):
    if ftype in PRIMITIVE_MAP:
        return PRIMITIVE_MAP[ftype]
    if ftype in by_ident:
        return by_ident[ftype]["name"]
    raise ValueError(f"unknown pico type '{ftype}'")


def build_model(types, selection, caps):
    by_ident = {entry["ident"]: entry for entry in types}
    by_name = {entry["name"]: entry for entry in types}

    selected = []
    for wanted in selection:
        wanted = wanted.strip()
        if not wanted:
            continue
        if wanted in by_name:
            selected.append(by_name[wanted])
        else:
            matches = [
                entry
                for entry in types
                if entry["ident"] == wanted or entry["name"].rsplit("/", 1)[-1] == wanted
            ]
            if not matches:
                raise ValueError(f"type '{wanted}' not found in pico type list")
            selected.append(matches[0])

    # Transitive closure over nested message dependencies.
    chosen = {}
    queue = list(selected)
    while queue:
        entry = queue.pop()
        if entry["name"] in chosen:
            continue
        chosen[entry["name"]] = entry
        raw_fields = parse_entries(entry["fields_raw"])
        for field in raw_fields:
            ftype = field["type"]
            if ftype not in PRIMITIVE_MAP and ftype in by_ident:
                queue.append(by_ident[ftype])

    model_types = []
    # Emit dependencies first so humans reading the JSON see leaves first.
    for entry in types:
        if entry["name"] not in chosen:
            continue
        fields = []
        for field in parse_entries(entry["fields_raw"]):
            resolved = dict(field)
            resolved["type"] = resolve_field_type(field["type"], by_ident)
            fields.append(resolved)
        model_types.append(
            {
                "name": entry["name"],
                "dds_type": entry["dds_type"],
                "rihs_hash": entry["rihs_hash"],
                "fields": fields,
            }
        )

    return {"caps": caps, "types": model_types}


def main():
    parser = argparse.ArgumentParser(description="pico-ROS type list -> Zenbedded IDL JSON")
    parser.add_argument("--pico-types", required=True, help="Path to example_types.h")
    parser.add_argument("--select", required=True, help="Comma separated type names")
    parser.add_argument("--out", required=True, help="Output JSON path")
    parser.add_argument("--max-string-len", type=int, default=32)
    parser.add_argument("--max-sequence-len", type=int, default=16)
    parser.add_argument("--max-string-sequence-len", type=int, default=8)
    args = parser.parse_args()

    caps = {
        "string": args.max_string_len,
        "sequence": args.max_sequence_len,
        "string_sequence": args.max_string_sequence_len,
    }
    try:
        types = parse_pico_types(args.pico_types)
        model = build_model(types, args.select.split(","), caps)
    except ValueError as error:
        print(f"[zenbedded] conversion failed: {error}", file=sys.stderr)
        return 1

    with open(args.out, "w") as handle:
        json.dump(model, handle, indent=2)
        handle.write("\n")
    names = ", ".join(entry["name"] for entry in model["types"])
    print(f"[zenbedded] wrote {len(model['types'])} type(s) to {args.out}: {names}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
