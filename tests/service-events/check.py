#!/usr/bin/env python3
"""Every service and action of our libraries and apps is sorted in services.json: may the topic <service>/_service_event show its
request and answer ("shown"), or only who called and when ("withheld": passwords, keys, typed text)?

    python3 check.py            fails on a service or action that is in no list, in the wrong one, or gone
    python3 check.py --list     prints the services that are in no list

Each line says why. What is unclear is withheld. "withheld" must be what the code says: create_service(..., ServiceIntrospection::Metadata). Services are found in the
source by create_service and by the small helpers that call it (serve), actions by ActionServer and its aliases.
"""
import json
import pathlib
import re
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SKIP = {"build", "_deps", ".git", "node_modules", "artifacts", "default-ws"}
CALL = re.compile(r"(?<![\w:])(?:[\w>()]+(?:\.|->))*(?:template )?(create_service|serve)\s*(<|\()")


def arguments(text, at):
    """The arguments of the call whose name ends at `at`, and the end of the call. Knows strings and comments."""
    out, start, depth, angle, i, inside = [], None, 0, 0, at, False
    while i < len(text):
        c = text[i]
        if text.startswith("//", i):
            i = text.find("\n", i)
            continue
        raw = re.match(r'R"(\w*)\(', text[i:i + 20])
        if raw:
            i = text.index(")" + raw[1] + '"', i) + len(raw[1]) + 2
            continue
        if c == '"' or (c == "'" and not text[i - 1].isalnum()):
            i += 1
            while text[i] != c:
                i += 2 if text[i] == "\\" else 1
        elif not inside and c == "<":
            angle += 1
        elif not inside and c == ">":
            angle -= 1
        elif c in "([{":
            depth += 1
            if not inside and angle <= 0:  # below 0: the > of a make_unique<...> around the name
                if c != "(":
                    return None
                inside, start = True, i + 1
        elif c in ")]}":
            depth -= 1
            if inside and depth == 0:
                return out + [text[start:i]], i + 1
        elif c == "," and inside and depth == 1:
            out.append(text[start:i])
            start = i + 1
        elif c == ";" and not inside:
            return None
        i += 1
    return None


def services():
    alias = re.compile(r"using (\w+) =\s*(?:\w+::)*ActionServer<")
    actions = {"ActionServer"}
    for top in ("libs", "examples", "tests"):
        for path in (ROOT / top).rglob("*.hpp"):
            if not SKIP & set(path.relative_to(ROOT).parts):
                actions |= set(alias.findall(path.read_text(encoding="utf-8")))
    for top in ("libs", "examples", "tests", "templates"):
        for path in sorted((ROOT / top).rglob("*.[ch]pp")):
            relative = path.relative_to(ROOT)
            if SKIP & set(relative.parts) or "tests" in relative.parts[1:]:
                continue
            text = path.read_text(encoding="utf-8")
            for call in CALL.finditer(text):
                found = arguments(text, call.end(1))
                if found is None or not found[0] or len(found[0]) < 2:
                    continue  # another function of that name
                args, end = found
                name = re.sub(r"\s+", " ", args[0]).strip()
                if re.match(r"(const|std::string|char)\b.*\w\s*&?\s*\w+$", name) and "(" not in name:
                    continue  # the declaration itself
                yield str(relative), name, "ServiceIntrospection::Metadata" in text[call.start():end]
            for call in re.finditer(r"\b(\w+)\b", text):
                if call[1] not in actions or relative.name == "action.hpp":
                    continue
                found = arguments(text, call.end(1))
                if found and len(found[0]) >= 3 and not re.search(r"\b(Context|Node)\s*&", found[0][0]):  # node, name, what it does
                    yield str(relative), "action " + re.sub(r"\s+", " ", found[0][1]).strip(), "ServiceIntrospection::Metadata" in text[call.start():found[1]]


def main():
    sorted_ = json.loads((HERE / "services.json").read_text(encoding="utf-8"))
    problems, seen = [], set()
    for file, name, metadata in services():
        entry = sorted_.get(file, {})
        shown, withheld = name in entry.get("shown", {}), name in entry.get("withheld", {})
        seen.add((file, name))
        if shown == withheld:
            problems.append(f"{file}: {name} is in no list of services.json" if not shown else f"{file}: {name} is in both lists")
        elif withheld and not metadata:
            problems.append(f"{file}: {name} is withheld in services.json, but the code does not say ServiceIntrospection::Metadata")
        elif shown and metadata:
            problems.append(f"{file}: {name} is shown in services.json, but the code says ServiceIntrospection::Metadata")
    for file, entry in sorted_.items():
        for name, why in [*entry.get("shown", {}).items(), *entry.get("withheld", {}).items()]:
            if not why:
                problems.append(f"{file}: {name} has no reason in services.json")
            if (file, name) not in seen:
                problems.append(f"{file}: {name} is in services.json, but not in the code")
    if "--list" in sys.argv:
        out = {}
        for file, name, metadata in services():
            out.setdefault(file, {}).setdefault("withheld" if metadata else "shown", []).append(name)
        print(json.dumps(out, indent=1, ensure_ascii=False))
        return 0
    print("\n".join(problems))
    print(f"{len(seen)} services and actions, {len(problems)} problems")
    return 1 if problems or not seen else 0


if __name__ == "__main__":
    sys.exit(main())
