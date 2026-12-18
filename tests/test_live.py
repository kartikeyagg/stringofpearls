import socket

from pearls.live import send


def test_refused_datagram_counts_as_packet_loss():
    class Refusing:
        def sendto(self, *a):
            raise PermissionError(1, "Operation not permitted")
    send(Refusing(), b"x", ("127.0.0.1", 9))          # must not raise
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
        rx.bind(("127.0.0.1", 0)); rx.settimeout(2)
        send(tx, b"pearl", rx.getsockname())
        assert rx.recv(16) == b"pearl"
