"""Lettura/scrittura minima di S-expression KiCad. Le stringhe tra virgolette restano di tipo Q."""
import re


class Q(str):
    """Stringa che nel file KiCad va scritta tra virgolette."""


_TOK = re.compile(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)', re.S)


def parse(text):
    stack = [[]]
    for m in _TOK.finditer(text):
        if m.group(2) == "(":
            stack.append([])
        elif m.group(2) == ")":
            node = stack.pop()
            stack[-1].append(node)
        elif m.group(3) is not None:
            stack[-1].append(m.group(3))
        else:
            stack[-1].append(Q(re.sub(r"\\(.)", lambda k: "\n" if k.group(1) == "n" else k.group(1), m.group(1))))
    return stack[0][0]


def _atom(a):
    if isinstance(a, Q):
        return '"' + a.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'
    if isinstance(a, float):
        return f"{a:.4f}".rstrip("0").rstrip(".")
    return str(a)


def dump(node, ind=0):
    if not isinstance(node, list):
        return _atom(node)
    if not any(isinstance(x, list) for x in node):
        return "(" + " ".join(_atom(x) for x in node) + ")"
    out, first = "(", True
    for x in node:
        if isinstance(x, list):
            out += "\n" + "\t" * (ind + 1) + dump(x, ind + 1)
        else:
            out += ("" if first else " ") + _atom(x)
        first = False
    return out + "\n" + "\t" * ind + ")"


def get(node, key):
    return next((x for x in node if isinstance(x, list) and x and x[0] == key), None)


def getall(node, key):
    return [x for x in node if isinstance(x, list) and x and x[0] == key]
