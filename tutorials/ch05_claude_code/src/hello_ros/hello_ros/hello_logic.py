"""ROS-independent helpers for the hello_sub node."""

import re

_HELLO_RE = re.compile(r'^hello (\d+)$')


def parse_hello_number(text):
    """Return N from a "hello N" string, or None if it does not match."""
    match = _HELLO_RE.match(text.strip())
    if match is None:
        return None
    return int(match.group(1))


def count_skipped(last, current):
    """
    Return how many numbers were skipped between last and current.

    last is the previously received number, or None for the first message.
    A repeated or older number counts as zero skipped.
    """
    if last is None:
        return 0
    return max(0, current - last - 1)
