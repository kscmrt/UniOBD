"""
Scripted app session against obdsim: python client.py PORT CMD [CMD ...]
Prints each command and the adapter's answer, like a terminal app would show.
"""
import socket
import sys


def main():
    port = int(sys.argv[1])
    s = socket.create_connection(("127.0.0.1", port), timeout=30)
    for cmd in sys.argv[2:]:
        s.sendall((cmd + "\r").encode())
        buf = b""
        while not buf.endswith(b">"):
            chunk = s.recv(4096)
            if not chunk:
                return
            buf += chunk
        text = buf.decode(errors="replace").rstrip(">").strip("\r")
        print(f"{cmd:<16} -> {text.replace(chr(13), ' | ')}")
    s.close()


if __name__ == "__main__":
    main()
