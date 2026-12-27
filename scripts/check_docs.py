#!/usr/bin/env python3
"""Check local Markdown links in current NAV documentation only. No doc command execution."""

import json
from pathlib import Path
import posixpath
import re
import sys
from urllib.parse import unquote

from check_boundaries import local_file

DOCUMENTS = (
    "README.md",
    "AGENTS.md",
    "src/AGENTS.md",
    "src/ros2/AGENTS.md",
    "docs/WORKFLOW.md",
    "docs/ARCHITECTURE.md",
    "docs/TOOLCHAIN.md",
    "docs/STANDARD_GAPS.md",
    "docs/开发工作流.md",
)
RULES_DIR = "docs/rules"

FENCE = re.compile(r"^[ \t]{0,3}(`{3,}|~{3,})")
INLINE_LINK = re.compile(r"!?\[[^\]\n]*\]\(([^)\n]+)\)")
REFERENCE_LINK = re.compile(r"^[ \t]{0,3}\[[^\]\n]+\]:[ \t]*(.+?)[ \t]*$")
SCHEME = re.compile(r"^[A-Za-z][A-Za-z0-9+.-]*:")


def mask_code(text):
    result = []
    fence = None
    for line in text.splitlines(keepends=True):
        newline = "\n" if line.endswith("\n") else ""
        match = FENCE.match(line)
        if fence is not None:
            if (match and match.group(1)[0] == fence[0]
                    and len(match.group(1)) >= len(fence) and not line[match.end():].strip()):
                fence = None
            result.append(newline)
            continue
        if match:
            fence = match.group(1)
            result.append(newline)
            continue
        output, index = [], 0
        while index < len(line):
            if line[index] == "`":
                end = index
                while end < len(line) and line[end] == "`":
                    end += 1
                ticks = line[index:end]
                close = line.find(ticks, end)
                if close == -1:
                    output.append(ticks)
                    index = end
                else:
                    index = close + len(ticks)
            else:
                output.append(line[index])
                index += 1
        result.append("".join(output))
    return "".join(result)


def link_destination(raw):
    raw = raw.strip()
    if raw.startswith("<"):
        end = raw.find(">")
        if end != -1:
            return raw[1:end].strip()
    return raw.split()[0] if raw else ""


def iter_links(text):
    for number, line in enumerate(mask_code(text).splitlines(), 1):
        for match in INLINE_LINK.finditer(line):
            yield number, link_destination(match.group(1))
        match = REFERENCE_LINK.match(line)
        if match:
            yield number, link_destination(match.group(1))


def selected_documents(root):
    root = Path(root)
    documents = []
    required_found = False
    for relative in DOCUMENTS:
        path = local_file(root, relative)
        if path.exists():
            if not path.is_file():
                raise ValueError(f"documentation path is not a file: {relative}")
            documents.append(path)
            required_found = True
    if not required_found:
        raise ValueError("required NAV documentation is missing")
    rules = local_file(root, RULES_DIR)
    if rules.exists():
        if not rules.is_dir():
            raise ValueError(f"documentation path is not a directory: {RULES_DIR}")
        for path in sorted(rules.glob("*.md")):
            relative = path.relative_to(root).as_posix()
            local_file(root, relative)
            if path.is_file():
                documents.append(path)
    return documents


def check_docs(root):
    root = Path(root)
    documents = selected_documents(root)
    errors = []
    for path in documents:
        relative = path.relative_to(root).as_posix()
        for number, target in iter_links(path.read_text(encoding="utf-8")):
            if not target or target.startswith("#"):
                continue
            if target.startswith("//") or SCHEME.match(target):
                continue
            link_path = target.split("#", 1)[0].split("?", 1)[0]
            if not link_path:
                continue
            link_path = unquote(link_path)
            if link_path.startswith("/"):
                errors.append(f"{relative}:{number}: link escapes NAV root: {target}")
                continue
            normalized = posixpath.normpath(posixpath.join(posixpath.dirname(relative), link_path))
            if normalized == ".." or normalized.startswith("../") or normalized.startswith("/"):
                errors.append(f"{relative}:{number}: link escapes NAV root: {target}")
                continue
            try:
                resolved = local_file(root, normalized)
            except ValueError as exc:
                errors.append(f"{relative}:{number}: {target}: {exc}")
                continue
            if not resolved.exists():
                errors.append(f"{relative}:{number}: missing local link target: {target}")
    return documents, errors


if __name__ == "__main__":
    root = Path(__file__).resolve().parent.parent
    try:
        documents, errors = check_docs(root)
        print(json.dumps({"checked": [p.relative_to(root).as_posix() for p in documents],
                          "errors": errors}, ensure_ascii=False, indent=2))
        sys.exit(bool(errors))
    except (ValueError, OSError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        sys.exit(1)
