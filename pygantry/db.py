"""Read-only database queries (PostgreSQL, TTU's hgcdb): the clean room's temperature and humidity.

LabVIEW: Classes/Assembly/Database Entry/Get_temperature_humidity_from_DB.vi, which calls
Main VIs/python_db/postgres_tools_supplementary.py get_temperature_humidity_from_db():

    SELECT log_timestamp, temp_c, rel_hum FROM temp_humidity
    WHERE log_location = '<Controllers/Temperature_humidity_log_location.txt>'
    AND log_timestamp::date = CURRENT_DATE ORDER BY log_no DESC LIMIT 1

pygantry runs the same query without the "today only" condition and returns the reading's time,
so an old reading shows as old instead of as nothing. The query is parameterized and read-only.

Connection: assembly_data/Database Config/conn.txt (host, database, user, password, one per
line; LabVIEW's file, copied; never committed). Driver: pg8000 (pure Python, works on the 32-bit
Python of the gantry PC).
"""
import datetime
import os

from . import config

CONN_FILE = os.path.join(config.ASSEMBLY_DATA, "Database Config", "conn.txt")
LOCATION_FILE = os.path.join(config.ASSEMBLY_DATA, "Controllers", "Temperature_humidity_log_location.txt")

QUERY_TH = ("SELECT log_timestamp, temp_c, rel_hum FROM temp_humidity "
            "WHERE log_location = :loc ORDER BY log_no DESC LIMIT 1")


class DBError(RuntimeError):
    pass


def conn_info(path=None):
    """(host, database, user, password) from conn.txt."""
    path = path or CONN_FILE
    if not os.path.exists(path):
        raise DBError("no database connection file (%s): copy LabVIEW's Assembly Data/Database Config/conn.txt"
                      % path)
    with open(path) as f:
        lines = [l.strip() for l in f]
    if len(lines) < 4 or not all(lines[:3]):
        raise DBError("conn.txt needs 4 lines: host, database, user, password")
    return tuple(lines[:4])


def log_location(path=None):
    path = path or LOCATION_FILE
    try:
        with open(path) as f:
            loc = f.read().strip()
    except OSError:
        loc = ""
    return loc or "main_clean_room"


def connect(timeout_s=5.0, info=None):
    import pg8000.native
    host, database, user, password = info or conn_info()
    port = 5432
    if ":" in host:
        host, port = host.rsplit(":", 1)
        port = int(port)
    try:
        return pg8000.native.Connection(user, host=host, database=database, password=password, port=port,
                                        timeout=timeout_s)
    except Exception as e:
        raise DBError("database not reachable (%s: %s)" % (type(e).__name__, e))


def temperature_humidity(timeout_s=5.0, location=None, now=None, conn=None):
    """The latest reading of the clean room: {"time", "temp_c", "rel_hum", "location",
    "age_min", "today"}. Raises DBError when the database cannot be read or has no reading."""
    loc = location or log_location()
    own = conn is None
    conn = conn or connect(timeout_s)
    try:
        rows = conn.run(QUERY_TH, loc=loc)
    except Exception as e:
        raise DBError("temperature/humidity query failed (%s: %s)" % (type(e).__name__, e))
    finally:
        if own:
            try:
                conn.close()
            except Exception:
                pass
    if not rows:
        raise DBError("no temperature/humidity reading for %r" % loc)
    ts, t, rh = rows[0]
    if now is None and isinstance(ts, datetime.datetime):
        now = datetime.datetime.now(ts.tzinfo)
    age = (now - ts).total_seconds() / 60.0 if now is not None and isinstance(ts, datetime.datetime) else None
    return {"time": ts, "temp_c": None if t is None else float(t), "rel_hum": None if rh is None else float(rh),
            "location": loc, "age_min": age,
            "today": isinstance(ts, datetime.datetime) and now is not None and ts.date() == now.date()}


def describe(r):
    """'T 21.3 C  RH 41.0 %  (10:58)' with a warning when the reading is not recent."""
    ts = r.get("time")
    when = ts.strftime("%H:%M") if isinstance(ts, datetime.datetime) else str(ts)
    if isinstance(ts, datetime.datetime) and not r.get("today"):
        when = ts.strftime("%Y-%m-%d %H:%M")
    text = "T %.1f C  RH %.1f %%  (%s)" % (r["temp_c"], r["rel_hum"], when)
    age = r.get("age_min")
    if age is not None and age > 60:
        text += "  OLD: %.0f h ago" % (age / 60.0)
    return text
