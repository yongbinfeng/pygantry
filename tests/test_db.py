"""Database reads (no network: a fake connection)."""
import datetime

import pytest

from pygantry import db


class FakeConn:
    def __init__(self, rows):
        self.rows, self.calls = rows, []

    def run(self, sql, **params):
        self.calls.append((sql, params))
        return self.rows

    def close(self):
        pass


def test_temperature_humidity_latest_reading():
    ts = datetime.datetime(2026, 11, 14, 11, 19, 53)
    c = FakeConn([[ts, 18.03, 40.8]])
    r = db.temperature_humidity(location="Gantry Room", now=ts + datetime.timedelta(minutes=6), conn=c)
    assert (r["temp_c"], r["rel_hum"], r["location"], r["today"]) == (18.03, 40.8, "Gantry Room", True)
    assert r["age_min"] == pytest.approx(6.0)
    sql, params = c.calls[0]
    assert params == {"loc": "Gantry Room"} and "Gantry Room" not in sql        # parameterized
    assert sql.lstrip().upper().startswith("SELECT")                            # read-only
    assert db.describe(r) == "T 18.0 C  RH 40.8 %  (11:19)"


def test_old_reading_is_marked():
    ts = datetime.datetime(2026, 11, 13, 9, 0)
    r = db.temperature_humidity(location="Gantry Room", now=datetime.datetime(2026, 11, 14, 11, 0),
                                conn=FakeConn([[ts, 20.0, 35.0]]))
    assert not r["today"] and "2026-11-13 09:00" in db.describe(r) and "OLD: 26 h ago" in db.describe(r)


def test_no_reading_and_missing_connection_file(tmp_path):
    with pytest.raises(db.DBError, match="no temperature/humidity reading"):
        db.temperature_humidity(location="Nowhere", conn=FakeConn([]))
    with pytest.raises(db.DBError, match="no database connection file"):
        db.conn_info(str(tmp_path / "conn.txt"))
    (tmp_path / "conn.txt").write_text("host\ndb\n")
    with pytest.raises(db.DBError, match="4 lines"):
        db.conn_info(str(tmp_path / "conn.txt"))


def test_location_is_the_gantry_room():
    assert db.log_location() == "Gantry Room"         # TTU; LabVIEW's file still says UCSB's main_clean_room
