"""The QR labels of the component trays and PUTs (operator 2026-12-12)."""
import numpy as np

from pygantry import labels, pickplace


def _qr(text, size=1920):
    import cv2
    code = cv2.QRCodeEncoder.create().encode(text)
    code = cv2.resize(code, None, fx=6, fy=6, interpolation=cv2.INTER_NEAREST)
    img = np.full((1080, size), 120, np.uint8)
    h, w = code.shape
    img[300:300 + h, 700:700 + w] = code
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def test_read_and_parse():
    assert labels.read(_qr("P3-PT-W-Hex")) == ["P3-PT-W-Hex"]
    assert labels.read(np.full((1080, 1920, 3), 120, np.uint8)) == []
    assert labels.parse("CT1-Hex") == {"what": "tray", "number": 1, "part": "Hex", "base": None, "text": "CT1-Hex"}
    assert labels.parse("P2-PT-Ti-Si") == {"what": "put", "number": 2, "part": "Si", "base": "Ti", "text": "P2-PT-Ti-Si"}
    assert labels.parse("P4-PT-CuW-Hex")["base"] == "W"
    assert labels.parse("HEXABOARD") is None and labels.parse("") is None


def test_expected_and_compare():
    t = [{"slot": 2, "pos": 1, "comp_tray": "2"}, {"slot": 2, "pos": 2, "comp_tray": "2"}]
    want = labels.expected(t, "LD Full sensor", {(2, 1): "Titanium", (2, 2): "CuW"}, pickplace.put_row)
    assert [(w["what"], w["number"], w["part"], w["base"]) for w in want] == [
        ("tray", 2, "Si", None), ("put", 3, "Si", "Ti"), ("put", 4, "Si", "W")]   # one tray label per slot
    assert want[0]["head"] == labels.TRAY_HEAD[2] and want[2]["head"] == labels.PUT_HEAD[4]
    assert labels.compare(want[0], ["CT2-Si"]) == ("CT2-Si", [])
    assert labels.compare(want[0], ["CT2-Hex"])[1] == [
        "component tray 2 (slot 2): the label says CT2-Hex, for hexaboards, but this run picks up silicons"]
    assert "a PUT for row 4, not 3" in labels.compare(want[1], ["P4-PT-Ti-Si"])[1][0]
    assert labels.compare(want[1], ["P3-PT-W-Si"])[1] == [
        "PUT row 3 (slot 2 pos 1): the label says P3-PT-W-Si, for a CuW baseplate, but the DB record of slot 2 "
        "pos 1 says titanium"]
    assert "names no baseplate" in labels.compare(want[1], ["P3-PT-Si"])[1][0]
    assert labels.compare(want[1], [])[0] is None
    assert "not read (no QR code)" in labels.compare(want[1], [])[1][0]
    # a tray's label in the PUT's picture is not the PUT's
    assert "not read (CT2-Si)" in labels.compare(want[1], ["CT2-Si"])[1][0]


def test_scan_tries_shifted_pictures():
    want = labels.expected([{"slot": 1, "pos": 1, "comp_tray": None}], "LD Full hexaboard", {(1, 1): "CuW"},
                           pickplace.put_row)
    heads = []

    def take(h):
        (name, head), = h.items()
        heads.append(head)
        return {name: _qr("P1-PT-W-Hex") if len(heads) == 3 else np.full((1080, 1920, 3), 120, np.uint8)}
    r = labels.scan(None, None, want, take=take)
    assert r == [{"place": "PUT row 1 (slot 1 pos 1)", "text": "P1-PT-W-Hex", "problems": []}]
    x, y = labels.PUT_HEAD[1]
    assert heads == [(x + dx, y + dy) for dx, dy in labels.RETRY_MM]
