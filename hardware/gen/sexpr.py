"""Minimal S-expression reader/writer for KiCad files."""


class Str(str):
    """A quoted string token (as opposed to a bare atom)."""


def parse(text):
    pos = 0
    n = len(text)
    stack = [[]]
    while pos < n:
        c = text[pos]
        if c == '(':
            stack.append([])
            pos += 1
        elif c == ')':
            done = stack.pop()
            stack[-1].append(done)
            pos += 1
        elif c == '"':
            pos += 1
            buf = []
            while text[pos] != '"':
                if text[pos] == '\\':
                    pos += 1
                    buf.append({'n': '\n', 't': '\t'}.get(text[pos], text[pos]))
                else:
                    buf.append(text[pos])
                pos += 1
            pos += 1
            stack[-1].append(Str(''.join(buf)))
        elif c.isspace():
            pos += 1
        else:
            start = pos
            while pos < n and not text[pos].isspace() and text[pos] not in '()"':
                pos += 1
            stack[-1].append(text[start:pos])
    return stack[0][0]


def quote(s):
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'


def dump(node, indent=0):
    if isinstance(node, Str):
        return quote(node)
    if not isinstance(node, list):
        return str(node)
    simple = all(not isinstance(x, list) for x in node)
    if simple:
        return '(' + ' '.join(dump(x) for x in node) + ')'
    pad = '  ' * (indent + 1)
    parts = []
    head = []
    for x in node:
        if isinstance(x, list):
            parts.append('\n' + pad + dump(x, indent + 1))
        elif not parts:
            head.append(dump(x))
        else:
            parts.append(' ' + dump(x))
    return '(' + ' '.join(head) + ''.join(parts) + ')'


def find(node, key):
    """Children lists whose head is key."""
    return [x for x in node if isinstance(x, list) and x and x[0] == key]


def first(node, key):
    r = find(node, key)
    return r[0] if r else None
