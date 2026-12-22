#!/usr/bin/env python3
"""Snapshot of the public API of the pytheia extension module.

The snapshot has two parts, both flat ``{key: entry}`` JSON objects:

``runtime.json``
    What can be seen by importing the extension: submodules, classes and their
    bases, methods, static methods, properties (and whether they are writable),
    free functions, module attributes and enums with their integer values.
    Binding library noise (pybind11 / nanobind internals, enum helpers) is left
    out, so snapshots of a pybind11 and a nanobind build can be compared.

``source.json``
    What the import cannot tell, because signatures are switched off: the
    argument names, defaults and return value policy of every overload, parsed
    from the C++ binding sources. Keys are ``module.Class.method``, so moving
    code between files does not change the result.

Usage:
    PYTHONPATH=src python dev/api_snapshot.py dump --out-dir /tmp/snapshot
    python dev/api_snapshot.py source --out /tmp/source.json
    python dev/api_snapshot.py diff dev/api_reference /tmp/snapshot

``diff`` exits non-zero if there is a difference.
"""

from __future__ import annotations

import argparse
import importlib
import json
import re
import sys
import types
from pathlib import Path

_REPO = Path(__file__).resolve().parents[1]
_EXTENSION = "pytheia.pytheia"

# ---------------------------------------------------------------------------
# Runtime part
# ---------------------------------------------------------------------------

# Dunders that are part of the public behaviour. All other dunders differ
# between binding libraries without meaning anything.
_PUBLIC_DUNDERS = {
    "__init__", "__call__", "__len__", "__bool__", "__iter__", "__next__",
    "__getitem__", "__setitem__", "__delitem__", "__contains__",
    "__add__", "__radd__", "__iadd__", "__sub__", "__rsub__", "__isub__",
    "__mul__", "__rmul__", "__imul__", "__truediv__", "__itruediv__",
    "__matmul__", "__neg__", "__pow__",
    "__eq__", "__ne__", "__lt__", "__le__", "__gt__", "__ge__",
    "__int__", "__float__", "__repr__", "__str__",
    "__copy__", "__deepcopy__", "__getstate__", "__setstate__",
}


def _is_enum(obj) -> bool:
    return isinstance(obj, type) and hasattr(obj, "__members__")


def _enum_int(member) -> int:
    # pybind11 members and Python enum members both have ``.value``.
    return int(getattr(member, "value", member))


def _is_public_member(name: str) -> bool:
    if name.startswith("__") and name.endswith("__"):
        return name in _PUBLIC_DUNDERS
    return not name.startswith(("_pybind11", "__", "_nb", "@"))


def _member_entry(raw) -> dict:
    type_name = type(raw).__name__
    if isinstance(raw, property):
        kind = "static_property" if "static" in type_name else "property"
        return {"kind": kind, "writable": raw.fset is not None}
    if isinstance(raw, staticmethod) or type_name == "nb_func":
        return {"kind": "static_method"}
    if isinstance(raw, classmethod):
        return {"kind": "class_method"}
    if callable(raw):
        return {"kind": "method"}
    return {"kind": "attribute", "type": type_name}


def runtime_snapshot() -> dict:
    root = importlib.import_module(_EXTENSION)
    entries: dict = {}
    class_keys: dict = {}
    classes: list = []

    def walk(module, prefix):
        for name in sorted(vars(module)):
            if name.startswith("__"):
                continue
            obj = vars(module)[name]
            key = f"{prefix}{name}"
            if isinstance(obj, types.ModuleType):
                if not obj.__name__.startswith(_EXTENSION):
                    continue
                entries[key] = {"kind": "module"}
                walk(obj, key + ".")
            elif isinstance(obj, type):
                if obj in class_keys:
                    entries[key] = {"kind": "alias", "of": class_keys[obj]}
                else:
                    class_keys[obj] = key
                    classes.append((key, obj))
            elif _is_enum(type(obj)):
                entries[key] = {
                    "kind": "enum_value",
                    "enum": type(obj).__name__,
                    "name": obj.name,
                    "value": _enum_int(obj),
                }
            elif callable(obj):
                entries[key] = {"kind": "function"}
            elif isinstance(obj, (bool, int, float, str)):
                entries[key] = {"kind": type(obj).__name__, "value": obj}
            else:
                entries[key] = {"kind": "attribute", "type": type(obj).__name__}

    walk(root, "")

    for key, cls in classes:
        if _is_enum(cls):
            entries[key] = {
                "kind": "enum",
                "members": {
                    name: _enum_int(member)
                    for name, member in sorted(cls.__members__.items())
                },
            }
            continue
        entries[key] = {
            "kind": "class",
            "bases": [class_keys[b] for b in cls.__bases__ if b in class_keys],
        }
        for name, raw in sorted(vars(cls).items()):
            if _is_public_member(name):
                entries[f"{key}.{name}"] = _member_entry(raw)

    return entries


# ---------------------------------------------------------------------------
# Source part
# ---------------------------------------------------------------------------

_TOKEN = re.compile(
    r"""
      (?P<comment>//[^\n]*|/\*.*?\*/)
    | (?P<preproc>^[ \t]*\#(?:[^\n]*\\\n)*[^\n]*)
    | (?P<raw>R"(?P<delim>[^(\s]*)\(.*?\)(?P=delim)")
    | (?P<string>"(?:\\.|[^"\\\n])*")
    | (?P<char>'(?:\\.|[^'\\\n])+')
    | (?P<number>\d[\w.']*)
    | (?P<ident>[A-Za-z_]\w*)
    | (?P<punct>::|->|\S)
    """,
    re.VERBOSE | re.DOTALL | re.MULTILINE,
)

_OPEN = {"(": ")", "[": "]", "{": "}"}
_CLOSE = set(_OPEN.values())
_NAMESPACES = ("py", "nb", "pybind11", "nanobind")


def _tokenize(text: str) -> list:
    return [
        m.group()
        for m in _TOKEN.finditer(text)
        if m.lastgroup not in ("comment", "preproc", "delim")
    ]


def _matching(tokens: list, i: int) -> int:
    """Index of the bracket which closes tokens[i]."""
    depth = 0
    for j in range(i, len(tokens)):
        if tokens[j] in _OPEN:
            depth += 1
        elif tokens[j] in _CLOSE:
            depth -= 1
            if depth == 0:
                return j
    raise ValueError("unbalanced brackets in binding sources")


def _skip_angles(tokens: list, i: int) -> int:
    """tokens[i] is '<'; returns the index after the matching '>'."""
    depth = 0
    while i < len(tokens):
        if tokens[i] in _OPEN:
            i = _matching(tokens, i)
        elif tokens[i] == "<":
            depth += 1
        elif tokens[i] == ">":
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    raise ValueError("unbalanced template brackets in binding sources")


def _split_args(tokens: list) -> list:
    """Splits an argument or parameter list at its top level commas."""
    parts, current, angles, i = [], [], 0, 0
    while i < len(tokens):
        token = tokens[i]
        if token in _OPEN:
            j = _matching(tokens, i)
            current.extend(tokens[i : j + 1])
            i = j + 1
            continue
        if token == "<" and current and re.match(r"[A-Za-z_]", current[-1]):
            angles += 1
        elif token == ">" and angles:
            angles -= 1
        if token == "," and not angles:
            parts.append(current)
            current = []
        else:
            current.append(token)
        i += 1
    if current:
        parts.append(current)
    return parts


def _strip_namespaces(tokens: list) -> list:
    out, i = [], 0
    while i < len(tokens):
        if tokens[i] in _NAMESPACES and i + 1 < len(tokens) and tokens[i + 1] == "::":
            i += 2
            continue
        out.append(tokens[i])
        i += 1
    return out


def _find_functions(tokens: list, module: str, functions: list) -> None:
    """Collects the function definitions at namespace level."""
    i = 0
    while i < len(tokens):
        token = tokens[i]
        if token == "namespace":
            while tokens[i] not in ("{", ";", "="):
                i += 1
            i += 1
        elif token == "(" and i and re.match(r"[A-Za-z_]", tokens[i - 1]):
            name = tokens[i - 1]
            end = _matching(tokens, i)
            j = end + 1
            while j < len(tokens) and tokens[j] in ("const", "noexcept"):
                j += 1
            if j < len(tokens) and tokens[j] == "{":
                body_end = _matching(tokens, j)
                params = []
                # PYBIND11_MODULE(name, m) / NB_MODULE(name, m) declare the
                # module, they are not parameter lists.
                if not name.endswith("_MODULE"):
                    for part in _split_args(tokens[i + 1 : end]):
                        if "=" in part:
                            part = part[: part.index("=")]
                        params.append((part[-1], part[:-1]))
                functions.append(
                    {
                        "name": name,
                        "module": module,
                        "params": params,
                        "body": tokens[j + 1 : body_end],
                    }
                )
                i = body_end + 1
            else:
                i = end + 1
        elif token == "{":
            i = _matching(tokens, i) + 1
        else:
            i += 1


def _is_module_param(type_tokens: list) -> bool:
    return any(t in ("module", "module_") for t in type_tokens)


def _is_helper(function: dict) -> bool:
    """A helper binds what its arguments say and is inlined at each call."""
    return any(not _is_module_param(t) for _, t in function["params"])


def _eval_string(tokens: list, env: dict):
    """Value of an expression made of literals and string variables, or None."""
    value = ""
    found = False
    for token in tokens:
        if token.startswith('"'):
            value += token[1:-1]
            found = True
        elif token in env and env[token][0] == "str":
            value += env[token][1]
            found = True
        elif token not in ("+", "(", ")", ".", "c_str", "std", "::", "string"):
            return None
    return value if found else None


def _parse_extra(tokens: list):
    """Classifies one extra argument of a ``def``."""
    tokens = _strip_namespaces(tokens)
    default = None
    if "=" in tokens:
        split = tokens.index("=")
        tokens, default = tokens[:split], "".join(tokens[split + 1 :])
    if tokens[:2] == ["arg", "("]:
        name = tokens[2][1:-1]
        rest = tokens[4:]
    elif len(tokens) >= 2 and tokens[0].startswith('"') and tokens[1] == "_a":
        name = tokens[0][1:-1]
        rest = tokens[2:]
    elif tokens[:1] in (["return_value_policy"], ["rv_policy"]):
        return "policy", tokens[-1]
    elif tokens[:1] == ["keep_alive"]:
        return "keep_alive", "".join(tokens)
    else:
        return None, None
    # ".none()" only says that None is allowed, which nanobind wants spelled out.
    if "noconvert" in rest:
        name += ":noconvert"
    if default is not None:
        name += "=" + default
    return "arg", name


def _find_class_aliases(tokens: list) -> set:
    """Names declared as ``using Name = py::class_<...>;``."""
    aliases = set()
    for i, token in enumerate(tokens):
        if token == "using" and tokens[i + 2 : i + 3] == ["="]:
            if "class_" in tokens[i + 3 : i + 6]:
                aliases.add(tokens[i + 1])
    return aliases


class _SourceSnapshot:
    def __init__(self, functions: list, aliases: set):
        self.aliases = aliases
        self.helpers = {f["name"]: f for f in functions if _is_helper(f)}
        self.functions = functions
        self.entries: dict = {}

    def run(self) -> dict:
        for function in self.functions:
            if _is_helper(function):
                continue
            env = {
                name: ("module", function["module"])
                for name, _ in function["params"]
            }
            self.interpret(function["body"], env, function["module"])
        return self.entries

    def record(self, target, is_static: bool, args: list) -> None:
        first = _strip_namespaces(args[0])
        if first[0].startswith('"'):
            name = _eval_string(args[0], {})
        elif first[0] in ("init", "new_", "pickle"):
            name = "__setstate__" if first[0] == "pickle" else "__init__"
        else:
            name = "operator " + "".join(first)
        overload: dict = {"args": []}
        if is_static:
            overload["static"] = True
        for extra in args[1:]:
            kind, value = _parse_extra(extra)
            if kind == "arg":
                overload["args"].append(value)
            elif kind is not None:
                overload[kind] = value
        key = ".".join(p for p in (target, name) if p)
        self.entries.setdefault(key, []).append(overload)

    def interpret(self, body: list, env: dict, module: str):
        """Walks one function body. Returns what the function returns."""
        chain = None  # what ``.def`` currently applies to
        returned = None
        assigned = None  # variable on the left of a pending "="
        in_return = False
        i = 0
        while i < len(body):
            token = body[i]
            following = body[i + 1] if i + 1 < len(body) else ""
            if token == ";":
                if in_return:
                    returned = chain
                chain, assigned, in_return = None, None, False
            elif token == "return":
                in_return = True
                if following in env and env[following][0] == "class":
                    chain = env[following][1]
            elif token == "=" and i:
                assigned = body[i - 1]
            elif (token == "class_" and following == "<") or (
                token in self.aliases
                and re.match(r"[A-Za-z_]", following)
                and body[i + 2 : i + 3] == ["("]
            ):
                i = _skip_angles(body, i + 1) if following == "<" else i + 1
                variable = None
                if body[i] != "(":
                    variable = body[i]
                    i += 1
                end = _matching(body, i)
                args = _split_args(body[i + 1 : end])
                name = _eval_string(args[1], env)
                if name is None:
                    raise ValueError("cannot evaluate class name: " + " ".join(args[1]))
                chain = f"{module}.{name}" if module else name
                for alias in (variable, assigned):
                    if alias:
                        env[alias] = ("class", chain)
                i = end
            elif token == "enum_":
                chain = None
            elif token in env and env[token][0] == "class" and following == ".":
                chain = env[token][1]
            elif token in env and env[token][0] == "module" and following == ".":
                if body[i + 2].startswith("def"):
                    chain = env[token][1]
            elif token == "." and following in ("def", "def_static"):
                end = _matching(body, i + 2)
                if chain is None:
                    raise ValueError("def without a known target: " + " ".join(body[i : end + 1]))
                self.record(chain, following == "def_static", _split_args(body[i + 3 : end]))
                i = end
            elif token in self.helpers and following in ("(", "<"):
                j = i + 1
                if following == "<":
                    j = _skip_angles(body, j)
                if j < len(body) and body[j] == "(":
                    end = _matching(body, j)
                    result = self.call(
                        self.helpers[token], _split_args(body[j + 1 : end]), env, module
                    )
                    if result is not None:
                        chain = result
                        if assigned:
                            env[assigned] = ("class", result)
                    i = end
            i += 1
        return returned

    def call(self, helper: dict, args: list, env: dict, module: str):
        inner = {}
        for (name, type_tokens), arg in zip(helper["params"], args):
            if _is_module_param(type_tokens):
                inner[name] = ("module", module)
            elif len(arg) == 1 and arg[0] in env:
                inner[name] = env[arg[0]]
            else:
                value = _eval_string(arg, env)
                if value is not None:
                    inner[name] = ("str", value)
        return self.interpret(helper["body"], inner, module)


def source_snapshot(source_dir: Path) -> dict:
    functions: list = []
    aliases: set = set()
    for path in sorted(source_dir.rglob("*")):
        if path.suffix not in (".cc", ".h"):
            continue
        parts = path.relative_to(source_dir).parts
        module = parts[0] if len(parts) > 1 else ""
        tokens = _tokenize(path.read_text(encoding="utf-8"))
        aliases |= _find_class_aliases(tokens)
        _find_functions(tokens, module, functions)
    return _SourceSnapshot(functions, aliases).run()


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------


def _write(entries: dict, path: Path | None) -> None:
    text = json.dumps(entries, indent=1, sort_keys=True) + "\n"
    if path is None:
        sys.stdout.write(text)
    else:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")


def diff_entries(old: dict, new: dict) -> list:
    lines = []
    for key in sorted(old.keys() | new.keys()):
        if key not in new:
            lines.append(f"removed {key}: {json.dumps(old[key], sort_keys=True)}")
        elif key not in old:
            lines.append(f"added   {key}: {json.dumps(new[key], sort_keys=True)}")
        elif old[key] != new[key]:
            lines.append(
                f"changed {key}: {json.dumps(old[key], sort_keys=True)}"
                f" -> {json.dumps(new[key], sort_keys=True)}"
            )
    return lines


def _diff(old: Path, new: Path) -> int:
    if old.is_dir():
        pairs = [(old / n, new / n) for n in ("runtime.json", "source.json")]
    else:
        pairs = [(old, new)]
    count = 0
    for a, b in pairs:
        lines = diff_entries(
            json.loads(a.read_text(encoding="utf-8")),
            json.loads(b.read_text(encoding="utf-8")),
        )
        print(f"{a.name}: {len(lines)} difference(s)")
        for line in lines:
            print("  " + line)
        count += len(lines)
    return 1 if count else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("runtime", "source", "dump"):
        p = sub.add_parser(name)
        if name != "runtime":
            p.add_argument("--src", type=Path, default=_REPO / "src" / "pytheia")
        if name == "dump":
            p.add_argument("--out-dir", type=Path, required=True)
        else:
            p.add_argument("--out", type=Path)
    p = sub.add_parser("diff")
    p.add_argument("old", type=Path)
    p.add_argument("new", type=Path)
    args = parser.parse_args()

    if args.command == "diff":
        return _diff(args.old, args.new)
    if args.command == "runtime":
        _write(runtime_snapshot(), args.out)
    elif args.command == "source":
        _write(source_snapshot(args.src), args.out)
    else:
        _write(source_snapshot(args.src), args.out_dir / "source.json")
        _write(runtime_snapshot(), args.out_dir / "runtime.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
