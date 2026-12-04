"""Execução: ``python -m app`` (lê a configuração de variáveis de ambiente/.env).

Equivale a ``uvicorn app.main:create_app --factory`` com o limite de tamanho de
mensagem WebSocket e o TLS (WSS) definidos pela configuração.
"""

from __future__ import annotations

import uvicorn

from app.config import get_settings


def main() -> None:
    s = get_settings()
    uvicorn.run(
        "app.main:create_app",
        factory=True,
        host=s.host,
        port=s.port,
        log_level=s.log_level.lower(),
        ws_max_size=s.max_message_bytes,
        ssl_certfile=s.tls_certfile,
        ssl_keyfile=s.tls_keyfile,
    )


if __name__ == "__main__":
    main()
