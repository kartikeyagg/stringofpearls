import threading
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from pearls.gui import H, simulate
from pearls.scenarios import SCENARIOS


def test_page_loads_with_every_scenario():
    srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        page = urllib.request.urlopen(f"http://127.0.0.1:{srv.server_port}/", timeout=5).read().decode()
    finally:
        srv.shutdown()
    assert all(f"value={k}>" in page for k in SCENARIOS) and "@OPTIONS@" not in page


@pytest.mark.parametrize("args", [("bogus", 5, 1), ("nominal", 2, 1), ("nominal", 5, 9), ("slow", 11, 1)])
def test_bad_input_is_rejected(args):
    with pytest.raises(ValueError):
        simulate(*args)
