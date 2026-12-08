"""The concrete openpi policy client shared by both stacks."""

from __future__ import annotations

from typing import Any, Mapping


class OpenpiPolicy:
    """A thin wrapper around ``openpi_client``'s websocket policy client."""

    def __init__(self, host: str, port: int) -> None:
        from openpi_client.websocket_client_policy import WebsocketClientPolicy

        self._client = WebsocketClientPolicy(host=host, port=port)

    def infer(self, request: Mapping[str, Any]) -> Any:
        """Send one observation request and return the raw server response."""
        return self._client.infer(dict(request))

    def metadata(self) -> Mapping[str, Any]:
        """The metadata the server sends on connect (checkpoint/config info)."""
        return dict(self._client.get_server_metadata())
