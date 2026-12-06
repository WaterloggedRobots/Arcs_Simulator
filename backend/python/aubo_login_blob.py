"""Print pyaubo_sdk's login encoding of a password (argv[1]).

The C# RPC client talks to the controller without pyaubo_sdk, but the SDK's
password encoding is not documented. For the factory password (123456) the
C# side has it built in; for any other one it runs this helper once, which
logs in to a throw-away local socket with the real SDK and prints what it sent.
Needs `pip install pyaubo-sdk` (Python 3.12).
"""
import socket
import struct
import sys
import threading

import pyaubo_sdk

pw = sys.argv[1] if len(sys.argv) > 1 else "123456"
srv = socket.socket()
srv.bind(("127.0.0.1", 0))
srv.listen(1)
port = srv.getsockname()[1]
got = {}


def serve():
    c, _ = srv.accept()
    buf = b""
    c.settimeout(5)
    while True:
        try:
            d = c.recv(65536)
        except Exception:
            break
        if not d:
            break
        buf += d
        while len(buf) >= 8:
            n = struct.unpack(">I", buf[4:8])[0]
            if len(buf) < 8 + n:
                break
            body, buf = buf[8:8 + n], buf[8 + n:]
            if body.startswith(b"__login__"):
                got["blob"] = body.split(b"\n")[2].decode()
                return
            rep = b'{"jsonrpc":"2.0","id":null,"result":0}'
            c.sendall(b"SOF\x01" + struct.pack(">I", len(rep)) + rep)


threading.Thread(target=serve, daemon=True).start()
cl = pyaubo_sdk.RpcClient()
cl.setRequestTimeout(500)
cl.connect("127.0.0.1", port)
try:
    cl.login("aubo", pw)
except Exception:
    pass
sys.__stdout__.write(got.get("blob", "") + "\n")
