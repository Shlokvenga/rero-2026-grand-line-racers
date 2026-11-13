"""What controller.py is allowed to contain. DO NOT EDIT (the grader has its own copy)."""
import ast

ALLOWED_IMPORTS = {"math", "numpy", "collections", "itertools", "functools"}
BANNED_NAMES = {"open", "exec", "eval", "compile", "__import__", "globals", "locals", "vars",
                "getattr", "setattr", "delattr", "input", "breakpoint", "island"}
# numpy can reach the file system through these, so they are off limits too
BANNED_ATTRS = {"os", "sys", "subprocess", "load", "loadtxt", "genfromtxt", "fromfile", "memmap",
                "save", "savetxt", "tofile", "DataSource", "testing", "f2py", "ctypeslib", "lib",
                "core", "compat", "distutils", "fromregex", "open_memmap", "ctypes", "savez", "dump"}


def check(source):
    """Returns a list of rule violations (empty list = fine)."""
    try:
        tree = ast.parse(source)
    except SyntaxError as e:
        return ["syntax error on line %s: %s" % (e.lineno, e.msg)]
    bad = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            names = [node.module or ""] if isinstance(node, ast.ImportFrom) else [a.name for a in node.names]
            for n in names:
                if n not in ALLOWED_IMPORTS:   # exact names only, so no numpy.testing and friends
                    bad.append("line %d: import of '%s' is not allowed" % (node.lineno, n))
            if isinstance(node, ast.ImportFrom):
                for al in node.names:
                    if al.name.startswith("_") or al.name in BANNED_ATTRS or al.name == "*":
                        bad.append("line %d: importing '%s' is not allowed" % (node.lineno, al.name))
        elif isinstance(node, ast.Name) and node.id in BANNED_NAMES:
            bad.append("line %d: '%s' is not allowed" % (node.lineno, node.id))
        elif isinstance(node, ast.Attribute) and (node.attr.startswith("_") or node.attr in BANNED_ATTRS):
            bad.append("line %d: '%s' is not allowed" % (node.lineno, node.attr))
    if not any(isinstance(n, ast.FunctionDef) and n.name == "control" for n in tree.body):
        bad.append("no top-level function called control")
    return bad
