"""Shared test helpers."""

import pytest

# Tests for code you're meant to write are marked with this. While the stub still raises
# NotImplementedError the test shows as "xfailed" (CI stays green). Once you implement the
# function it must pass; when it does, delete the marker so a regression fails loudly.
todo_stub = pytest.mark.xfail(
    raises=NotImplementedError, reason="stub: implement it, then remove this marker"
)
