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
Generate statically sized Zenbedded codecs from a ROS IDL type model.

The input is a compact JSON description of one or more message types. It is
intentionally close to the rosidl type description (name, DDS type, RIHS hash,
ordered fields) so a thin adapter (see pico_type_list_to_json.py) can produce it
from the pico-ROS X-macro type list or from real rosidl JSON.

Only fixed-size messages are supported. "Fixed-size" means the CDR payload size
is known after Codec::init() and never changes, exactly like the hand-written
JointStateCodec (whose num_joints is fixed at init). The generator accepts:

  * primitive scalars,
  * fixed arrays of primitives (T[N]),
  * sequences of primitives whose count is fixed at init and bounded by
    IDL_MAX_SEQUENCE_LEN,
  * singular strings and sequences of strings whose contents are fixed at init
    and bounded by IDL_MAX_STRING_LEN / IDL_MAX_STRING_SEQUENCE_LEN,
  * singular nested messages that are themselves fixed-size.

It rejects (with a clear error) wstring, unbounded nesting, arrays/sequences of
nested messages, recursive types, and unions.

Usage:
  generate_idl_codecs.py --types idl_types.json --out <include-dir>

Outputs, under <include-dir>:
  zenbedded_idl/idl_config.hpp     capacity constants
  zenbedded_idl/<type>.hpp         one codec per type
  zenbedded_idl/idl_types.hpp      umbrella header
  zenbedded_generated/rihs_entries.inc  RIHS ledger entries
"""

import argparse
import json
import os
import re
import sys

# name -> (C type, size, Writer/Reader method, zero literal)
PRIMITIVES = {
    "bool": ("bool", 1, "boolean", "false"),
    "byte": ("uint8_t", 1, "u8", "0"),
    "char": ("uint8_t", 1, "u8", "0"),
    "int8": ("int8_t", 1, "i8", "0"),
    "uint8": ("uint8_t", 1, "u8", "0"),
    "int16": ("int16_t", 2, "i16", "0"),
    "uint16": ("uint16_t", 2, "u16", "0"),
    "int32": ("int32_t", 4, "i32", "0"),
    "uint32": ("uint32_t", 4, "u32", "0"),
    "int64": ("int64_t", 8, "i64", "0"),
    "uint64": ("uint64_t", 8, "u64", "0"),
    "float32": ("float", 4, "f32", "0.0f"),
    "float64": ("double", 8, "f64", "0.0"),
}

UNSUPPORTED = {"wstring", "long double", "longdouble"}

# Types already present in zenbedded_transport/include/zenbedded_transport/rihs_ledger.h.
BUILTIN_DDS_TYPES = {
    "sensor_msgs::msg::dds_::JointState_",
    "control_msgs::msg::dds_::JointCommand_",
    "sensor_msgs::msg::dds_::Imu_",
}


class GenerateError(Exception):
    pass


def load_model(path):
    with open(path) as handle:
        model = json.load(handle)

    caps = {
        "string": int(model.get("caps", {}).get("string", 32)),
        "sequence": int(model.get("caps", {}).get("sequence", 16)),
        "string_sequence": int(model.get("caps", {}).get("string_sequence", 8)),
    }
    for key, value in caps.items():
        if value < 0:
            raise GenerateError(f"cap '{key}' must be >= 0")

    types = {}
    order = []
    for entry in model.get("types", []):
        name = entry["name"]
        if name in types:
            raise GenerateError(f"duplicate type '{name}'")
        types[name] = {
            "name": name,
            "dds_type": entry["dds_type"],
            "rihs_hash": entry["rihs_hash"],
            "fields": entry["fields"],
        }
        order.append(name)

    if not types:
        raise GenerateError("no types in model")

    return caps, types, order


def classify(field, types):
    """Return (kind, element info). Raises on unsupported constructs."""
    ftype = field["type"]
    is_array = "array" in field
    is_sequence = bool(field.get("sequence", False))

    if ftype in UNSUPPORTED:
        raise GenerateError(f"field '{field['name']}': '{ftype}' is not fixed-size")

    if ftype == "string":
        if is_array:
            raise GenerateError(
                f"field '{field['name']}': fixed arrays of strings are not supported"
            )
        if is_sequence:
            return ("seqstring", None)
        return ("string", None)

    if ftype in PRIMITIVES:
        ctype, size, method, zero = PRIMITIVES[ftype]
        info = {"ctype": ctype, "size": size, "method": method, "zero": zero}
        if is_array:
            count = int(field["array"])
            if count < 0:
                raise GenerateError(f"field '{field['name']}': negative array size")
            return ("array", dict(info, count=count))
        if is_sequence:
            return ("seq", info)
        return ("scalar", info)

    if ftype in types:
        if is_array or is_sequence:
            raise GenerateError(
                f"field '{field['name']}': arrays/sequences of nested messages are not supported"
            )
        return ("nested", ftype)

    raise GenerateError(
        f"field '{field['name']}': unknown type '{ftype}' (missing from model or primitives)"
    )


def check_cycles(types):
    state = {}

    def visit(name, stack):
        if state.get(name) == "done":
            return
        if state.get(name) == "active":
            raise GenerateError("recursive type: " + " -> ".join(stack + [name]))
        state[name] = "active"
        for field in types[name]["fields"]:
            kind, info = classify(field, types)
            if kind == "nested":
                visit(info, stack + [name])
        state[name] = "done"

    for name in types:
        visit(name, [])


def walk_fields(fields, types, caps, prefix=""):
    """
    Flatten fields into wire-ordered ops, expanding nested messages inline.

    Returns (ops, value_leaves, init_leaves). No aggregate alignment is emitted
    for a singular nested message, matching ROS 2 Fast-CDR (members align
    individually).
    """
    ops = []
    value_leaves = []
    init_leaves = []
    for field in fields:
        path = f"{prefix}{field['name']}"
        kind, info = classify(field, types)
        if kind == "nested":
            sub_ops, sub_values, sub_inits = walk_fields(
                types[info]["fields"], types, caps, prefix=path + "_"
            )
            ops.extend(sub_ops)
            value_leaves.extend(sub_values)
            init_leaves.extend(sub_inits)
        elif kind == "scalar":
            ops.append({"op": "scalar", "path": path, **info})
            value_leaves.append({"kind": "scalar", "path": path, **info})
        elif kind == "array":
            ops.append({"op": "array", "path": path, **info})
            value_leaves.append({"kind": "array", "path": path, **info})
        elif kind == "seq":
            ops.append({"op": "seq", "path": path, **info})
            value_leaves.append({"kind": "seq", "path": path, **info})
            init_leaves.append({"kind": "seq", "path": path})
        elif kind == "string":
            ops.append({"op": "string", "path": path})
            init_leaves.append({"kind": "string", "path": path})
        elif kind == "seqstring":
            ops.append({"op": "seqstring", "path": path})
            init_leaves.append({"kind": "seqstring", "path": path})
        else:  # pragma: no cover - classify() is exhaustive
            raise GenerateError(f"unhandled kind {kind}")
    return ops, value_leaves, init_leaves


def align_cursor(cursor, alignment):
    if alignment <= 1:
        return cursor
    if cursor <= 4:
        return 4
    return 4 + ((cursor - 4 + alignment - 1) & ~(alignment - 1))


def measure_max(ops, caps):
    """Upper bound on the CDR payload size, using the configured capacities."""
    cursor = 4
    for op in ops:
        kind = op["op"]
        if kind == "scalar":
            cursor = align_cursor(cursor, op["size"]) + op["size"]
        elif kind == "array":
            cursor = align_cursor(cursor, op["size"]) + op["count"] * op["size"]
        elif kind == "seq":
            cursor = align_cursor(cursor, 4) + 4
            cursor = align_cursor(cursor, op["size"]) + caps["sequence"] * op["size"]
        elif kind == "string":
            cursor = align_cursor(cursor, 4) + 4 + caps["string"] + 1
        elif kind == "seqstring":
            cursor = align_cursor(cursor, 4) + 4
            for _ in range(caps["string_sequence"]):
                cursor = align_cursor(cursor, 4) + 4 + caps["string"] + 1
        else:  # pragma: no cover
            raise GenerateError(f"unhandled op {kind}")
    return cursor


def codec_name(type_name):
    return type_name.rsplit("/", 1)[-1] + "Codec"


def file_name(type_name):
    return re.sub(r"[^a-z0-9]+", "_", type_name.lower()).strip("_") + ".hpp"


def format_fields(items, indent="    "):
    return "\n".join(indent + item for item in items) if items else ""


def emit_type_header(entry, ops, value_leaves, init_leaves, caps):
    cname = codec_name(entry["name"])
    guard = "ZENBEDDED_IDL__GENERATED__" + re.sub(r"[^A-Z0-9]+", "_", entry["name"].upper())
    max_size = measure_max(ops, caps)

    value_lines = []
    for leaf in value_leaves:
        if leaf["kind"] == "scalar":
            value_lines.append(f"{leaf['ctype']} {leaf['path']};")
        elif leaf["kind"] == "array":
            value_lines.append(f"{leaf['ctype']} {leaf['path']}[{leaf['count']}];")
        elif leaf["kind"] == "seq":
            value_lines.append(f"const {leaf['ctype']} * {leaf['path']};")

    init_lines = []
    for leaf in init_leaves:
        if leaf["kind"] == "string":
            init_lines.append(f"const char * {leaf['path']};")
        elif leaf["kind"] == "seq":
            init_lines.append(f"uint32_t {leaf['path']}_count;")
        elif leaf["kind"] == "seqstring":
            init_lines.append(f"const char ** {leaf['path']};")
            init_lines.append(f"uint32_t {leaf['path']}_count;")

    ctx_lines = []
    for leaf in init_leaves:
        if leaf["kind"] == "string":
            ctx_lines.append(f"char {leaf['path']}[IDL_MAX_STRING_LEN + 1]{{}};")
        elif leaf["kind"] == "seq":
            ctx_lines.append(f"uint32_t {leaf['path']}_count = 0;")
        elif leaf["kind"] == "seqstring":
            ctx_lines.append(
                f"char {leaf['path']}[IDL_MAX_STRING_SEQUENCE_LEN][IDL_MAX_STRING_LEN + 1]{{}};"
            )
            ctx_lines.append(f"uint32_t {leaf['path']}_count = 0;")
    ctx_lines.append("size_t payload_size = 0;")
    ctx_lines.append("bool overflow = false;")

    init_body = ["(void)template_buffer;", "c.overflow = false;"]
    for leaf in init_leaves:
        if leaf["kind"] == "string":
            init_body.append(
                f"if (cdr::exceeds_max(p.{leaf['path']}, IDL_MAX_STRING_LEN)) "
                "{ c.overflow = true; }"
            )
            init_body.append(
                f"cdr::copy_capped(c.{leaf['path']}, sizeof(c.{leaf['path']}), p.{leaf['path']});"
            )
        elif leaf["kind"] == "seq":
            init_body.append(
                f"if (p.{leaf['path']}_count > IDL_MAX_SEQUENCE_LEN) {{ c.overflow = true; }}"
            )
            init_body.append(
                f"c.{leaf['path']}_count = p.{leaf['path']}_count > IDL_MAX_SEQUENCE_LEN "
                f"? IDL_MAX_SEQUENCE_LEN : p.{leaf['path']}_count;"
            )
        elif leaf["kind"] == "seqstring":
            init_body.append(
                f"if (p.{leaf['path']}_count > IDL_MAX_STRING_SEQUENCE_LEN) "
                "{ c.overflow = true; }"
            )
            init_body.append(
                f"const uint32_t {leaf['path']}_n = p.{leaf['path']}_count > "
                f"IDL_MAX_STRING_SEQUENCE_LEN ? IDL_MAX_STRING_SEQUENCE_LEN : "
                f"p.{leaf['path']}_count;"
            )
            init_body.append(f"c.{leaf['path']}_count = {leaf['path']}_n;")
            init_body.append(f"for (uint32_t i = 0; i < {leaf['path']}_n; ++i) {{")
            init_body.append(
                f"  if (cdr::exceeds_max(p.{leaf['path']}[i], IDL_MAX_STRING_LEN)) "
                "{ c.overflow = true; }"
            )
            init_body.append(
                f"  cdr::copy_capped(c.{leaf['path']}[i], "
                f"sizeof(c.{leaf['path']}[i]), p.{leaf['path']}[i]);"
            )
            init_body.append("}")
    init_body.append("c.payload_size = measure(c);")

    measure_body = ["size_t n = cdr::kHeaderSize;"]
    write_body = ["cdr::Writer w(buffer, c.payload_size);", "w.header();"]
    read_body = [
        "(void)c;",
        "cdr::Reader r(buffer, size);",
        "if (!r.header()) { return false; }",
    ]
    for op in ops:
        kind = op["op"]
        path = op["path"]
        if kind == "scalar":
            measure_body.append(f"n = cdr::align_cursor(n, {op['size']});")
            measure_body.append(f"n += {op['size']};")
            write_body.append(f"w.{op['method']}(v.{path});")
            read_body.append(f"v.{path} = r.{op['method']}();")
        elif kind == "array":
            measure_body.append(f"n = cdr::align_cursor(n, {op['size']});")
            measure_body.append(f"n += {op['count']} * {op['size']};")
            write_body.append(f"for (size_t i = 0; i < {op['count']}; ++i)")
            write_body.append("{")
            write_body.append(f"  w.{op['method']}(v.{path}[i]);")
            write_body.append("}")
            read_body.append(f"for (size_t i = 0; i < {op['count']}; ++i)")
            read_body.append("{")
            read_body.append(f"  v.{path}[i] = r.{op['method']}();")
            read_body.append("}")
        elif kind == "seq":
            measure_body.append("n = cdr::align_cursor(n, 4);")
            measure_body.append("n += 4;")
            measure_body.append(f"n = cdr::align_cursor(n, {op['size']});")
            measure_body.append(f"n += static_cast<size_t>(c.{path}_count) * {op['size']};")
            write_body.append(f"w.u32(c.{path}_count);")
            write_body.append(f"for (uint32_t i = 0; i < c.{path}_count; ++i)")
            write_body.append("{")
            write_body.append(
                f"  w.{op['method']}(v.{path} != nullptr ? v.{path}[i] : "
                f"static_cast<{op['ctype']}>({op['zero']}));"
            )
            write_body.append("}")
            read_body.append("{")
            read_body.append("  const uint32_t count = r.u32();")
            read_body.append("  if (count > IDL_MAX_SEQUENCE_LEN) { return false; }")
            read_body.append(f"  const uint8_t * raw = r.data({op['size']}, count, {op['size']});")
            read_body.append(
                f"  v.{path} = (count == 0 || raw == nullptr) ? nullptr : "
                f"reinterpret_cast<const {op['ctype']} *>(raw);"
            )
            read_body.append("}")
        elif kind == "string":
            measure_body.append("n = cdr::align_cursor(n, 4);")
            measure_body.append(f"n += 4 + cdr::bounded_strlen(c.{path}, IDL_MAX_STRING_LEN) + 1;")
            write_body.append(f"w.string(c.{path}, IDL_MAX_STRING_LEN);")
            read_body.append("(void)r.string();")
        elif kind == "seqstring":
            measure_body.append("n = cdr::align_cursor(n, 4);")
            measure_body.append("n += 4;")
            measure_body.append(f"for (uint32_t i = 0; i < c.{path}_count; ++i)")
            measure_body.append("{")
            measure_body.append("  n = cdr::align_cursor(n, 4);")
            measure_body.append(
                f"  n += 4 + cdr::bounded_strlen(c.{path}[i], IDL_MAX_STRING_LEN) + 1;"
            )
            measure_body.append("}")
            write_body.append(f"w.u32(c.{path}_count);")
            write_body.append(f"for (uint32_t i = 0; i < c.{path}_count; ++i)")
            write_body.append("{")
            write_body.append(f"  w.string(c.{path}[i], IDL_MAX_STRING_LEN);")
            write_body.append("}")
            read_body.append("{")
            read_body.append("  const uint32_t count = r.u32();")
            read_body.append("  if (count > IDL_MAX_STRING_SEQUENCE_LEN) { return false; }")
            read_body.append("  for (uint32_t i = 0; i < count; ++i) { (void)r.string(); }")
            read_body.append("}")
        else:  # pragma: no cover
            raise GenerateError(f"unhandled op {kind}")

    read_body.append("return r.ok();")

    return f"""// Generated by zenbedded_transport/tools/generate_idl_codecs.py. Do not edit.
#ifndef {guard}
#define {guard}

#include <stddef.h>
#include <stdint.h>

#include <zenbedded_rcl/cdr_fixed.hpp>
#include "zenbedded_idl/idl_config.hpp"

namespace zenbedded
{{
namespace idl
{{

struct {cname}
{{
  static constexpr const char * ros2_msg_type = "{entry['dds_type']}";
  static constexpr const char * kRihsHash = "{entry['rihs_hash']}";
  static constexpr bool kSelfContained = true;
  static constexpr size_t kMaxPayloadSize = {max_size};

  struct InitParams
  {{
{format_fields(init_lines)}
  }};

  struct Ctx
  {{
{format_fields(ctx_lines)}
  }};

  struct Value
  {{
{format_fields(value_lines)}
  }};

  static void init(Ctx & c, const InitParams & p, uint8_t * template_buffer)
  {{
{format_fields(init_body)}
  }}

  static size_t payload_size(const Ctx & c)
  {{
    return c.overflow ? (kMaxPayloadSize + 1) : c.payload_size;
  }}

  static size_t measure(const Ctx & c)
  {{
{format_fields(measure_body)}
    return n;
  }}

  static void write(const Ctx & c, const Value & v, uint8_t * buffer)
  {{
{format_fields(write_body)}
  }}

  static bool read(const Ctx & c, const uint8_t * buffer, size_t size, Value & v)
  {{
{format_fields(read_body)}
  }}
}};

}}  // namespace idl
}}  // namespace zenbedded

#endif  // {guard}
"""


def emit_config(caps):
    return f"""// Generated by zenbedded_transport/tools/generate_idl_codecs.py. Do not edit.
#ifndef ZENBEDDED_IDL__GENERATED__IDL_CONFIG_HPP_
#define ZENBEDDED_IDL__GENERATED__IDL_CONFIG_HPP_

// Capacities from the IDL type model. Payload sizes are fixed after init().

constexpr size_t IDL_MAX_STRING_LEN = {caps['string']};
constexpr size_t IDL_MAX_SEQUENCE_LEN = {caps['sequence']};
constexpr size_t IDL_MAX_STRING_SEQUENCE_LEN = {caps['string_sequence']};

#endif  // ZENBEDDED_IDL__GENERATED__IDL_CONFIG_HPP_
"""


def emit_umbrella(entries, files):
    includes = "\n".join(f'#include "zenbedded_idl/{name}"' for name in files)
    return f"""// Generated by zenbedded_transport/tools/generate_idl_codecs.py. Do not edit.
#ifndef ZENBEDDED_IDL__GENERATED__IDL_TYPES_HPP_
#define ZENBEDDED_IDL__GENERATED__IDL_TYPES_HPP_

#include "zenbedded_idl/idl_config.hpp"

{includes}

#endif  // ZENBEDDED_IDL__GENERATED__IDL_TYPES_HPP_
"""


def emit_rihs(entries):
    lines = ["// Generated by zenbedded_transport/tools/generate_idl_codecs.py. Do not edit."]
    for entry in entries:
        if entry["dds_type"] in BUILTIN_DDS_TYPES:
            continue
        lines.append(f'  {{"{entry["dds_type"]}", "{entry["rihs_hash"]}"}},')
    return "\n".join(lines) + "\n"


def generate(model_path, out_dir):
    caps, types, order = load_model(model_path)
    check_cycles(types)

    idl_dir = os.path.join(out_dir, "zenbedded_idl")
    rihs_dir = os.path.join(out_dir, "zenbedded_generated")
    os.makedirs(idl_dir, exist_ok=True)
    os.makedirs(rihs_dir, exist_ok=True)

    seen_codecs = {}
    files = []
    entries = []
    for name in order:
        entry = types[name]
        cname = codec_name(name)
        if cname in seen_codecs:
            raise GenerateError(
                f"codec name collision: '{cname}' for '{name}' and '{seen_codecs[cname]}'"
            )
        seen_codecs[cname] = name
        ops, value_leaves, init_leaves = walk_fields(entry["fields"], types, caps)
        fname = file_name(name)
        files.append(fname)
        entries.append(entry)
        with open(os.path.join(idl_dir, fname), "w") as handle:
            handle.write(emit_type_header(entry, ops, value_leaves, init_leaves, caps))

    with open(os.path.join(idl_dir, "idl_config.hpp"), "w") as handle:
        handle.write(emit_config(caps))
    with open(os.path.join(idl_dir, "idl_types.hpp"), "w") as handle:
        handle.write(emit_umbrella(entries, files))
    with open(os.path.join(rihs_dir, "rihs_entries.inc"), "w") as handle:
        handle.write(emit_rihs(entries))

    print(
        f"[zenbedded] generated {len(entries)} IDL codec(s) in {idl_dir} "
        f"(string<={caps['string']}, sequence<={caps['sequence']}, "
        f"string_sequence<={caps['string_sequence']})"
    )


def main():
    parser = argparse.ArgumentParser(
        description="Generate Zenbedded codecs from an IDL type model"
    )
    parser.add_argument("--types", required=True, help="Path to idl_types.json")
    parser.add_argument("--out", required=True, help="Output include directory")
    args = parser.parse_args()
    try:
        generate(args.types, args.out)
    except GenerateError as error:
        print(f"[zenbedded] IDL generation failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
