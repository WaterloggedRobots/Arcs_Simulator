"""Used by the "Block demo" program (user_files/paths/Block demo <date time>.arcspath): run as a script, and its functions called from blocks."""
import math


def add(a, b=0):
    return a + b


def describe(*values):
    """The type of everything a block passed in."""
    return ", ".join(type(v).__name__ for v in values)


def ready():
    """Joint angles (rad) for a move joints block."""
    return [0.0, 0.0, math.pi / 2, 0.0, math.pi / 2, 0.0]


if __name__ == "__main__":
    print("block_demo.py ran on its own: 2 + 3 =", add(2, 3))
