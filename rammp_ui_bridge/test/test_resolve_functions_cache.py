"""Unit test for ``UnrealRemoteWebsocket.resolve_functions()``'s cache
resilience: a transient UE response of zero registered presets (no
exception raised) must not wipe out an already-known-good function
resolution.

Regression test for a live bug (2026-12-01): UE briefly reported zero
presets (observed right after a successful resolution a few seconds
earlier, with no "failed to list presets" warning -- i.e. ``get_presets()``
returned ``[]`` without raising), and ``resolve_functions()`` unconditionally
overwrote ``self._function_resolution`` with the resulting empty dict,
making every subsequent ``call_resolved_function`` fall back to its
hardcoded DisplayName (and re-log the "not resolved" warning) even though
the function had already been resolved moments before.

Bypasses ``__init__`` (which spawns real background threads/an asyncio
event loop to connect to UE over a websocket) via ``object.__new__`` --
only the attributes ``resolve_functions()`` itself touches are set up.
"""

import asyncio

from rammp_ui_bridge.unreal_remote_websocket import UnrealRemoteWebsocket


def _make_client() -> UnrealRemoteWebsocket:
    client = object.__new__(UnrealRemoteWebsocket)
    client._function_resolution = {}
    client._last_logged_resolution = None
    return client


def test_empty_presets_list_keeps_last_known_resolution():
    client = _make_client()
    known_good = {"UpdateDetectedObjects": {"preset": "RCPS", "display_name": "Update Detected Objects"}}
    client._function_resolution = dict(known_good)

    async def _empty_get_presets(timeout=None):
        return []

    client.get_presets = _empty_get_presets

    result = asyncio.run(client.resolve_functions())

    assert result == known_good
    assert client._function_resolution == known_good


def test_empty_presets_list_on_first_resolution_stays_empty():
    # No prior resolution to fall back to -- the no-clobber behavior above
    # must not fabricate a resolution that was never actually found.
    client = _make_client()

    async def _empty_get_presets(timeout=None):
        return []

    client.get_presets = _empty_get_presets

    result = asyncio.run(client.resolve_functions())

    assert result == {}
    assert client._function_resolution == {}
