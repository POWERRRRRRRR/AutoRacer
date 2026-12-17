"""Keyboard and text views of the same choices. No task or hardware decisions."""
from contextlib import contextmanager
import os
import select
import shutil
import sys
import termios
import tty
import unicodedata

from .common import Invalid, require


class Back(Exception):
    """Return one level without committing an edit."""


def interactive():
    return (sys.stdin.isatty() and sys.stdout.isatty()
            and os.environ.get("TERM", "") not in ("", "dumb", "unknown"))


@contextmanager
def screen():
    """Restore the operator's previous terminal contents after leaving the menu."""
    if not interactive():
        yield
        return
    print("\033[?1049h", end="", flush=True)
    try:
        yield
    finally:
        print("\033[?25h\033[?1049l", end="", flush=True)


def _width(char):
    if unicodedata.combining(char):
        return 0
    return 2 if unicodedata.east_asian_width(char) in ("W", "F") else 1


def cells(text):
    return sum(map(_width, text))


def clean(text):
    return "".join(ch if ch.isprintable() else " " for ch in str(text))


def fit(text, width):
    """Clip by terminal cells, never by byte length. Reserve the last column."""
    text = clean(text)
    if cells(text) <= width:
        return text
    used = 0
    for index, char in enumerate(text):
        used += _width(char)
        if used >= width:
            return text[:index] + "…"
    return text


def pad(text, width):
    clipped = fit(text, width)
    return clipped + " " * (width - cells(clipped))


def size():
    columns, rows = shutil.get_terminal_size((80, 24))
    # Some line terminals and session recorders report a successful 0×0 query.
    return min(98, max(20, (columns or 80) - 3)), rows or 24


def shortcut(index):
    """No ambiguous prefixes such as 1 and 10 in single-key menus."""
    if not interactive() or index <= 9:
        return str(index)
    alphabet = "abcdefghijklmnoprstuvwxyz"  # Q always returns.
    return alphabet[index - 10] if index < 10 + len(alphabet) else ":" + str(index)


def style(text, code):
    if not interactive() or "NO_COLOR" in os.environ:
        return text
    return "\033[" + code + "m" + text + "\033[0m"


def _header(title, badge, width):
    name = "AutoRacer  /  " + title
    gap = width - cells(badge) - cells(name)
    if badge and gap >= 2:
        head = style(name, "1;36") + " " * gap + style(badge, "1;32" if "通过" in badge else "1;33")
    else:
        head = style(fit(name + ("  " + badge if badge else ""), width), "1;36")
    return [head, style("─" * width, "2")]


def _draw(lines, *, redraw=True):
    # Compose the entire frame before touching the display.
    prefix = "\033[H\033[2J" if redraw and interactive() else "\n"
    print(prefix + "\n".join("  " + row for row in lines), flush=True)


def page(title, lines=(), *, redraw=True):
    width, _ = size()
    _draw(_header(title, "", width) + [fit(line, width) for line in lines], redraw=redraw)


def pause():
    if sys.stdin.isatty() and sys.stdout.isatty():
        input("\n  回车返回  ")


@contextmanager
def _keyboard():
    """Keep line input and signal handling intact outside the picker."""
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd, termios.TCSANOW)
        print("\033[?25l", end="", flush=True)
        yield fd
    finally:
        try:
            termios.tcsetattr(fd, termios.TCSANOW, saved)
        finally:
            print("\033[?25h", end="", flush=True)


def _key(fd):
    data = os.read(fd, 1)
    if not data or data == b"\x04":
        raise EOFError
    if data in (b"\r", b"\n"):
        return "enter"
    if data != b"\x1b":
        return data.decode("ascii", "replace").lower()
    if not select.select([fd], [], [], .08)[0]:
        return "escape"
    # Consume one escape sequence, including the numeric part of function keys.
    lead = os.read(fd, 1)
    if lead not in (b"[", b"O"):
        return ""
    for _ in range(24):
        if not select.select([fd], [], [], .08)[0]:
            break
        ch = os.read(fd, 1)
        if b"@" <= ch <= b"~":
            return {b"A": "up", b"B": "down", b"H": "home", b"F": "end"}.get(ch, "")
    return ""


def document(text):
    """Page complete details without relying on an alternate screen's scrollback."""
    width, height = size()
    rows = []
    for line in text.splitlines():
        start = used = 0
        for i, char in enumerate(line):
            n = _width(char)
            if used + n > width:
                rows.append(line[start:i])
                start, used = i, 0
            used += n
        rows.append(line[start:])
    count = max(1, height - 5)
    last = max(0, (len(rows) - 1) // count)
    pos = 0
    with _keyboard() as fd:
        while True:
            head = _header("完整参数", f"{pos + 1} / {last + 1}", width)
            _draw(head + rows[pos * count:(pos + 1) * count] + ["↑ ↓ 翻页   0 返回"])
            key = _key(fd)
            if key in ("0", "q", "escape"):
                return
            if key in ("enter", "down", " "):
                pos = min(pos + 1, last)
            if key == "up":
                pos = max(pos - 1, 0)


def frame(title, rows, cursor, *, intro=(), badge="", note="", groups=None, home=False,
          controls=True, width=77, height=24):
    """A row contains a stable shortcut, its internal value and a readable label."""
    head = _header(title, badge, width) + [fit(text, width) for text in intro]
    foot = []
    if note:
        color = "0" if home and note.startswith("选择任务") else "32" if note.startswith(("已保存", "方案已检查")) else "33"
        foot.append(style(fit(note, width), color))
    back = "Q 退出" if home else "0 返回"
    keys = "↑ ↓ 移动   回车选择   快捷键无需回车   " if controls else "输入标记或名称，再按回车   "
    foot.extend((style("─" * width, "2"), fit(keys + back, width)))
    # Leave one blank row so the final newline never scrolls the header off screen.
    space = height - len(head) - len(foot) - 1
    groups = groups or {}
    show_groups = len(rows) + len(groups) <= space
    spacious = controls and bool(groups) and len(rows) + 2 * len(groups) <= space
    view = max(1, space) if controls else len(rows)
    first = min(max(0, cursor - view // 2), max(0, len(rows) - view))
    if view < len(rows):
        foot[-1] = fit(f"{cursor + 1}/{len(rows)}   " + keys + back, width)
    body = []
    for i in range(first, min(len(rows), first + view)):
        key, value, label = rows[i]
        if show_groups and value in groups:
            if spacious and (i or intro):
                body.append("")
            body.append(style(fit(groups[value], width), "1;36"))
        selected = controls and i == cursor
        prefix = ("› " if selected else "  ") + f"{key.upper():>2}   "
        text = fit(prefix + label, width)
        if selected:
            body.append(style(pad(text, width), "1;7"))
        else:
            body.append(style(prefix, "1;33" if value == "run" else "36") + text[len(prefix):])
    if spacious and note and not intro:
        body.append("")
    return head + body + foot


def menu(title, rows, *, intro=(), badge="", note="", groups=None, home=False, initial=None,
         fresh_input=False):
    """Hotkeys in an ANSI terminal, exact identifiers or short codes in text mode."""
    require(rows, "没有可用选项")
    hot = {key.lower(): value for key, value, _ in rows}
    require(len(hot) == len(rows), "快捷键重复")
    cursor = next((i for i, row in enumerate(rows) if row[1] == initial), 0)
    live = interactive()
    error = ""
    fresh_fd = sys.stdin.fileno() if fresh_input and sys.stdin.isatty() else None
    first_draw = True

    def draw():
        nonlocal first_draw
        width, height = size()
        _draw(frame(title, rows, cursor, intro=intro, badge=badge, note=error or note,
                    groups=groups, home=home, controls=live, width=width, height=height))
        # Ignore keys sent while the task was resolving, before the action was visible.
        if first_draw and fresh_fd is not None:
            try:
                termios.tcflush(fresh_fd, termios.TCIFLUSH)
            except (termios.error, OSError):
                raise Invalid("无法清除终端输入，已取消操作") from None
        first_draw = False

    if not live:
        draw()
        while True:
            if fresh_fd is None:
                answer = input("  选择 > ").strip()
            else:
                # Read a fresh terminal line, bypassing any buffered input from other pages.
                print("  选择 > ", end="", flush=True)
                line = os.read(fresh_fd, 4096)
                if not line:
                    raise EOFError
                answer = line.decode(errors="replace").strip()
            if answer.lower() in ("0", "q"):
                raise Back
            if answer.lower() in hot:
                return hot[answer.lower()]
            for _, value, _ in rows:
                if answer == value:
                    return value
            print("  选项无效，请输入左侧标记。")
    while True:
        with _keyboard() as fd:
            draw()
            key = _key(fd)
            if key in hot or key in ("0", "escape", "q", "enter"):
                # A whole pasted shortcut (e.g. 5 + Enter) belongs to this screen.
                # Never submit the next page or its input field with the tail.
                termios.tcflush(fd, termios.TCIFLUSH)
        error = ""
        if key in ("escape", "0", "q"):
            raise Back
        if key == "enter":
            return rows[cursor][1]
        if key in hot and len(key) == 1:
            return hot[key]
        if key in ("up", "down", "\t"):
            cursor = (cursor + (-1 if key == "up" else 1)) % len(rows)
        elif key in ("home", "end"):
            cursor = 0 if key == "home" else len(rows) - 1
        elif key == ":":
            name = input("  名称或编号 > ").strip()
            if len(name) <= 6 and name.isdecimal() and 0 < int(name) <= len(rows):
                return rows[int(name) - 1][1]
            for _, value, _ in rows:
                if name == value:
                    return value
            error = "未找到该选项。"
        else:
            error = "选项无效，请用方向键或左侧快捷键。"
