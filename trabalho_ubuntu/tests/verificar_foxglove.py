"""Valida o handshake local e o anúncio das interfaces Foxglove."""
import base64
import hashlib
import json
import socket
import struct
import time

KEY = 'dGhlIHNhbXBsZSBub25jZQ=='
TOPICOS = {'/lidar_percecao/resultados', '/lidar_percecao/marcadores', '/lidar_percecao/perfil', '/tf_static'}

with socket.create_connection(('127.0.0.1', 8765), timeout=5) as conn:
    conn.sendall((
        'GET / HTTP/1.1\r\nHost: localhost:8765\r\nUpgrade: websocket\r\n'
        f'Connection: Upgrade\r\nSec-WebSocket-Key: {KEY}\r\nSec-WebSocket-Version: 13\r\n'
        'Sec-WebSocket-Protocol: foxglove.sdk.v1\r\n\r\n'
    ).encode())
    with conn.makefile('rb') as f:
        status = f.readline().decode().strip()
        cabecalhos = {}
        while (linha := f.readline().decode().strip()):
            k, v = linha.split(':', 1)
            cabecalhos[k.lower()] = v.strip()
        esperado = base64.b64encode(hashlib.sha1((KEY+'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
        assert '101' in status and cabecalhos['sec-websocket-accept'] == esperado and cabecalhos[
            'sec-websocket-protocol'] == 'foxglove.sdk.v1'
        canais = set()
        deadline = time.monotonic() + 6
        while canais & TOPICOS != TOPICOS and time.monotonic() < deadline:
            tipo, comprimento = f.read(2)
            if comprimento == 126:
                comprimento = struct.unpack('!H', f.read(2))[0]
            elif comprimento == 127:
                comprimento = struct.unpack('!Q', f.read(8))[0]
            dados = f.read(comprimento)
            if tipo & 15 == 1:
                msg = json.loads(dados)
                if msg.get('op') == 'advertise':
                    canais.update(c['topic'] for c in msg['channels'])
        assert TOPICOS <= canais, canais
        print(json.dumps(dict(handshake=status, protocolo=cabecalhos['sec-websocket-protocol'],
                              topicos=sorted(canais & TOPICOS)), indent=2))
