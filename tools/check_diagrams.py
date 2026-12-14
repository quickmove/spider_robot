#!/usr/bin/env python3
"""
check_diagrams.py — 检查 Markdown 代码块里的 ASCII 图是否能对齐

为什么需要：等宽字体只保证「同一字体里的窄字符」推进宽度一致，并不保证
所有字符都等宽。框线字符 ─ │ ┌ ┐ └ ┘ 与箭头 → ← ▲ ▼ ▶ 的 Unicode
East Asian Width 是 A（Ambiguous，歧义宽度）：在纯西文里算 1 格，在含
CJK 字体的栈里算 2 格。同一张图里中英文混排，字体一换就整体错位。
这类问题只在别人的机器上复现，本地怎么调都看不出，所以放到构建期拦。

规则：
1. 非 mermaid 代码块内出现框线/三角字符即视为「ASCII 图」，图中禁止再出现
   任何 East Asian Width = A 的字符（含箭头），统一改用 ASCII（+ - | -> 等）。
2. 以 | 或 + 开头、并以 | 或 + 结尾的连续边框行，显示宽度必须一致
   （中文按 2 格计）。这条同时校验框内中文的补空格是否正确。
3. 报告 file:line，发现问题退出码 1。

mermaid 块不检查：它由渲染器排版，不依赖等宽字体。

用法:
    python3 tools/check_diagrams.py            # 检查 README.md 与 docs/*.md
    python3 tools/check_diagrams.py a.md b.md  # 只检查指定文件
"""

from __future__ import annotations

import sys
import unicodedata
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent

# 出现这些字符就说明作者在手工画框/箭头，正是会错位的写法
TRIGGER = set("─│┌┐└┘├┤┬┴┼═║╔╗╚╝╠╣╦╩╬►◄▲▼▶◀")

# 框线行：去掉左侧缩进后以 +/| 开头，且行尾也落在 +/| 上
FRAME_CHARS = "+|"


def is_frame(line: str) -> bool:
    """边框行：以 +/| 开头并收尾，且至少两个边框字符。

    只含一个 | 的行是竖向连接线（不是框），不能参与宽度比较：
    它的长度取决于连接点位置，与框宽无关。
    """
    rstrip = line.rstrip()
    left = rstrip.lstrip()
    return (
        len(left) >= 2
        and left[0] in FRAME_CHARS
        and left[-1] in FRAME_CHARS
        and sum(ch in FRAME_CHARS for ch in left) >= 2
    )


def display_width(text: str) -> int:
    """按终端两格制的显示宽度；中文/全角 2 格，组合字符 0 格。"""
    width = 0
    for ch in text:
        if unicodedata.combining(ch):
            continue
        width += 2 if unicodedata.east_asian_width(ch) in ("W", "F", "A") else 1
    return width


def is_ambiguous(ch: str) -> bool:
    return unicodedata.east_asian_width(ch) == "A"


def iter_blocks(path: Path):
    """产出 (起始行号, 语言, [(行号, 内容), ...])，跳过 mermaid 块。"""
    lines = path.read_text(encoding="utf-8").splitlines()
    fence = False
    lang = ""
    start = 0
    body: list[tuple[int, str]] = []
    for no, line in enumerate(lines, 1):
        stripped = line.strip()
        if stripped.startswith("```") or stripped.startswith("~~~"):
            if not fence:
                fence = True
                lang = stripped.lstrip("`~").strip().lower()
                start = no
                body = []
            else:
                fence = False
                if lang != "mermaid":
                    yield start, lang, body
                body = []
            continue
        if fence:
            body.append((no, line))
    # 未闭合的围栏当普通文本，不检查


def check_block(path: Path, start: int, lang: str, body: list[tuple[int, str]]) -> list[str]:
    errors: list[str] = []
    diagram = any(any(ch in TRIGGER for ch in line) for _, line in body)

    if diagram:
        for no, line in body:
            bad = sorted({ch for ch in line if is_ambiguous(ch) or ch in TRIGGER})
            if bad:
                shown = " ".join(f"{ch}(U+{ord(ch):04X})" for ch in bad)
                errors.append(
                    f"{path}:{no}: ASCII 图里禁止歧义宽度字符: {shown}。"
                    f"改用 ASCII（+ - | -> 等），或改用 mermaid"
                )

    group: list[tuple[int, str]] = []
    for no, line in body:
        rstrip = line.rstrip()
        if is_frame(rstrip):
            group.append((no, rstrip))
            continue
        errors.extend(check_group(path, group))
        group = []
    errors.extend(check_group(path, group))
    return errors


def check_group(path: Path, group: list[tuple[int, str]]) -> list[str]:
    if len(group) < 2:
        return []
    widths = {no: display_width(line) for no, line in group}
    if len(set(widths.values())) == 1:
        return []
    detail = ", ".join(f"第{no}行={width}格" for no, width in widths.items())
    return [
        f"{path}:{group[0][0]}: 边框行宽度不一致（{detail}）。"
        f"中文按 2 格补空格，或改成 ASCII 无框写法"
    ]


def main(argv: list[str]) -> int:
    if argv:
        files = [Path(p) for p in argv]
    else:
        files = [REPO / "README.md"] + sorted((REPO / "docs").glob("*.md"))

    errors: list[str] = []
    blocks = 0
    frames = 0
    for path in files:
        if not path.exists():
            errors.append(f"{path}: 文件不存在")
            continue
        for start, lang, body in iter_blocks(path):
            blocks += 1
            frames += sum(1 for _, line in body if is_frame(line))
            errors.extend(check_block(path, start, lang, body))

    if errors:
        print(f"[FAIL] {len(errors)} 处 ASCII 图问题")
        for err in errors:
            print("  " + err)
        return 1

    print(f"[OK] 检查 {len(files)} 个文件、{blocks} 个代码块、{frames} 行框线，全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
