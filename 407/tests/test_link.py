import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / 'tools'))
from f407_link import Client, Peer, bench_test

peer = Peer(sys.argv[1])
try:
    bench_test(Client(peer))
finally:
    peer.close()
