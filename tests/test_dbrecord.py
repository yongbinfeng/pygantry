"""The assembly record for the parts database (no network: a fake connection)."""
import datetime
import json
import time

import pytest

from pygantry import db, dbrecord as R

NOW = datetime.datetime(2026, 11, 15, 15, 0, 0)


class FakeConn:
    """Records every statement; `existing` are the (table, name) pairs the database already has."""

    def __init__(self, existing=(), fail_on=None):
        self.calls, self.existing, self.fail_on = [], set(existing), fail_on

    def run(self, sql, **kw):
        self.calls.append((" ".join(sql.split()), kw))
        if self.fail_on and self.fail_on in sql:
            raise RuntimeError("boom")
        if sql.startswith("SELECT 1 FROM "):
            table = sql.split()[3]
            return [[1]] if (table, kw["n"]) in self.existing else []
        if "RETURNING" in sql:
            return [[42]]
        return []

    def statements(self):
        return [s.split(" (")[0].split(" SET")[0] for s, _ in self.calls if not s.startswith("SELECT")]

    def close(self):
        pass


def _proto(**kw):
    rec = R.new("proto")
    rec.update(base_layer_id="320-BAFLWIH03151", top_layer_id="101253_0", stack_name="320PLF3WDTT0155",
               position=3, put_position=3, ass_tray_id="2", comp_tray_id="2", put_id="1", operator="kcowling",
               glue_batch="WI0372125_NOV12", temp_c=17.3, rel_hum=41.7, sen_grade="A", date="2026-11-15",
               time_begin="14:57:40", time_end="15:46:17")
    rec.update(kw)
    return rec


def _module(**kw):
    rec = _proto(ass_type="module", base_layer_id="320PLF3WDTT0155", top_layer_id="320XLF4DME01155",
                 stack_name="320MLF3WDTT0155", sen_grade="")
    rec.update(kw)
    return rec


def test_names_as_in_ttus_database():
    assert R.prefix(R.new("proto")) == "320PLF3WDTT"
    assert R.prefix(R.new("module")) == "320MLF3WDTT"
    p = R.parse_name("320-PLF3WDTT-0154")
    assert p == {"ass_type": "proto", "resolution": "LD", "geometry": "Full", "sen_thickness": 300,
                 "bp_material": "CuW", "roc_version": "HGCROCV3d", "institution": "TTU", "serial": "0154"}
    assert R.parse_name("320PLF3WDTT154") is None
    assert R.module_name_for("320PLF3WDTT0154") == "320MLF3WDTT0154"
    assert R.lv_position(2, 1) == 3 and R.col_row(3) == (2, 1) and R.col_row(4) == (2, 2)


LV_IDS = {"ass_tray_id": "11", "comp_tray_id": "21", "put_id": "41"}        # LabVIEW's first digits (sensor)


def test_check_errors_warnings_and_dummy():
    assert R.check(_proto(**LV_IDS)) == ([], [])
    assert R.check(_module(ass_tray_id="11", comp_tray_id="31", put_id="51")) == ([], [])
    errors, warnings = R.check(_proto(base_layer_id=""))
    assert errors == [] and "dummy run" in warnings[0] and R.is_dummy(_proto(top_layer_id=" "))
    errors, _ = R.check(_proto(operator="", put_id="", stack_name="320PLF3"))
    assert "no operator" in errors and "no PUT ID" in errors and any("is not a name" in e for e in errors)


def test_protomodule_name_from_the_module_label():
    assert R.proto_name_for("320MLF3TDTT0922") == "320PLF3TDTT0922"
    assert R.proto_name_for("320-MLF3TDTT0922") == "320PLF3TDTT0922"
    assert R.proto_name_for("320PLF3TDTT0922") == "" and R.proto_name_for("320BAFLWIH03151") == ""


def test_module_record_with_the_protomodule_runs_names_is_refused():
    """Operator 2026-12-11: the module form kept the protomodule run's names (a P name and the
    baseplate ID). Each is an error, so Push sends nothing."""
    mod = dict(ass_tray_id="11", comp_tray_id="31", put_id="51")
    errors, _ = R.check(_module(stack_name="320PLF3WDTT0155", base_layer_id="320BAFLWIH03151", **mod))
    assert any("is a protomodule name" in e and "320MLF3WDTT0155" in e for e in errors)
    assert any("not a protomodule name" in e and "baseplate" in e for e in errors)
    errors, _ = R.check(_module(base_layer_id="320PLF3WDTT0156", **mod))           # another protomodule
    assert any("does not match its protomodule" in e and "320MLF3WDTT0156" in e for e in errors)
    errors, _ = R.check(_proto(stack_name="320MLF3WDTT0155", **LV_IDS))
    assert any("is a module name" in e for e in errors)
    with pytest.raises(R.RecordError):
        R.push(_module(stack_name="320PLF3WDTT0155", base_layer_id="320BAFLWIH03151", **mod), conn=FakeConn())


def test_labview_part_checks():
    """Check valid stack ID.vi: the name, the baseplate and sensor (protomodule), the hexaboard
    and the ROC letters (module), tray and PUT first digits; word for word."""
    w = R.labview_checks(_proto(stack_name="320PLF2WDTT0155", **LV_IDS))               # 200 um in the name
    assert w == ["For the given geometry/sensor_thickness/material/density, we expect 320PLF3W type serial "
                 "number. You have provided 320PLF2WDTT0155."]
    w = R.labview_checks(_proto(base_layer_id="320BAFLTKA01964", **LV_IDS))            # a Ti baseplate, CuW chosen
    assert len(w) == 1 and "we expect 320BAFLW type serial number. You have provided 320BAFLTKA01964" in w[0]
    assert R.labview_checks(_proto(base_layer_id="320BAFLTKA01964", bp_material="Titanium",
                                   stack_name="320PLF3TDTT0155", **LV_IDS)) == []
    w = R.labview_checks(_proto(top_layer_id="200144_0", **LV_IDS))                    # a 200 um sensor
    assert len(w) == 1 and "we expect 1XXXXX type serial number (300 um LD). You have provided 200144_0 " \
                           "(200 um LD)" in w[0]
    assert R.sensor_kind("250001_0") == (200, "HD", "Wafer")                           # 25 before 2
    assert R.labview_checks(_proto(top_layer_id="250001_0", resolution="HD", sen_thickness=200,
                                   stack_name="320PHF2WDTT0155", base_layer_id="320BAFHW00001", **LV_IDS)) == []
    w = R.labview_checks(_proto(top_layer_id="201253_0", resolution="HD", sen_thickness=200,     # 2: 200 um LD
                                stack_name="320PHF2WDTT0155", base_layer_id="320BAFHW00001", **LV_IDS))
    assert len(w) == 1 and "we expect 25XXXXX" in w[0] and "(200 um LD)" in w[0]
    mod = dict(ass_tray_id="11", comp_tray_id="31", put_id="51")
    w = R.labview_checks(_module(top_layer_id="320XHF4DME01155", **mod))
    assert len(w) == 1 and "we expect 320XLF type serial number" in w[0]
    w = R.labview_checks(_module(top_layer_id="320XLF4CME01155", **mod))               # V3c board, V3d protomodule
    assert w == ["320PLF3WDTT0155 is defined as a HGCROCV3d protomodule. 320XLF4CME01155 is defined as a "
                 "HGCROCV3c hexaboard. If this is unintended, please replace the hexaboard or rename the "
                 "protomodule before continuing assembly."]
    # TTU's plain tray/PUT IDs (2, 2, 1): LabVIEW's first-digit rule is not used (operator 2026-11-15)
    assert R.labview_checks(_proto()) == [] and R.check(_proto()) == ([], [])
    assert R.labview_checks(_module(ass_tray_id="3", comp_tray_id="1", put_id="2")) == []
    errors, warnings = R.check(_proto(top_layer_id="200144_0"))
    assert errors == [] and len(warnings) == 1                                         # a question, not a stop


def test_rows_like_labview():
    r = R.rows(_proto(comment="edge chip"), NOW)["proto_assembly"]
    assert (r["proto_name"], r["bp_name"], r["sen_name"]) == ("320PLF3WDTT0155", "320BAFLWIH03151", "101253_0")
    assert (r["bp_position"], r["sen_position"], r["put_position"], r["region"]) == ("3", "3", "3", "1")
    assert (r["pos_col"], r["pos_row"]) == (2, 1)
    assert (r["sen_tray_id"], r["sen_put_id"], r["ass_tray_id"]) == ("2", "1", "2")
    assert (r["temp_c"], r["rel_hum"]) == ("17.300000", "41.700000")                # text, as LabVIEW
    assert r["comment"] == "edge chip; " and r["ass_run_date"] == datetime.date(2026, 11, 15)
    assert r["ass_time_begin"] == datetime.time(14, 57, 40)
    m = R.rows(_module(), NOW)
    assert m["module_info"]["sen_thickness"] == 300.0 and m["module_info"]["institution"] == "TTU"
    assert m["module_assembly"]["hxb_put_id"] == "1" and m["module_assembly"]["pml_position"] == "3"
    no_time = R.rows(_proto(time_begin="", date=""), NOW)["proto_assembly"]
    assert no_time["ass_time_begin"] == datetime.time(15, 0) and no_time["ass_run_date"] == NOW.date()


def test_push_protomodule_new_and_known_parts():
    c = FakeConn()
    res = R.push(_proto(), conn=c, now=NOW)
    assert res["no"] == 42 and res["table"] == "proto_assembly"
    assert c.statements() == ["START TRANSACTION", "INSERT INTO proto_assembly", "INSERT INTO baseplate",
                              "INSERT INTO sensor", "COMMIT"]
    assert all("320PLF3WDTT0155" not in s and "101253_0" not in s for s, _ in c.calls)   # parameterized
    c = FakeConn(existing={("baseplate", "320BAFLWIH03151"), ("sensor", "101253_0")})
    R.push(_proto(sen_grade=""), conn=c, now=NOW)
    assert c.statements() == ["START TRANSACTION", "INSERT INTO proto_assembly", "UPDATE baseplate",
                              "UPDATE sensor", "COMMIT"]
    sensor = [kw for s, kw in c.calls if s.startswith("UPDATE sensor")][0]
    assert sensor["proto_no"] == 42 and "grade" not in sensor                        # no empty grade written


def test_push_module():
    c = FakeConn(existing={("hexaboard", "320XLF4DME01155")})
    res = R.push(_module(), conn=c, now=NOW)
    assert res["table"] == "module_info"
    assert c.statements() == ["START TRANSACTION", "INSERT INTO module_info", "INSERT INTO module_assembly",
                              "UPDATE proto_assembly", "UPDATE module_info", "UPDATE hexaboard", "COMMIT"]
    ma = [kw for s, kw in c.calls if s.startswith("INSERT INTO module_assembly")][0]
    assert ma["module_no"] == 42 and ma["module_name"] == "320MLF3WDTT0155"


def test_push_refuses_or_rolls_back():
    with pytest.raises(R.RecordError, match="dummy"):
        R.push(_proto(base_layer_id=""), conn=FakeConn())
    with pytest.raises(R.RecordError, match="no operator"):
        R.push(_proto(operator=""), conn=FakeConn())
    c = FakeConn(existing={("proto_assembly", "320PLF3WDTT0155")})
    with pytest.raises(R.RecordError, match="already in the database"):
        R.push(_proto(), conn=c)
    assert c.statements() == ["START TRANSACTION", "ROLLBACK"]
    c = FakeConn(fail_on="INSERT INTO sensor")
    with pytest.raises(db.DBError, match="nothing written"):
        R.push(_proto(), conn=c)
    assert c.statements()[-1] == "ROLLBACK" and "COMMIT" not in c.statements()


def test_from_assembly_save_and_remember(tmp_path):
    rec = R.from_assembly(R.new("module"), "Protomodule LD Full", 2, 2, "3", {"component_tray": "2"},
                          NOW - datetime.timedelta(minutes=30), NOW)
    assert (rec["ass_type"], rec["position"], rec["put_position"]) == ("proto", 4, 4)
    assert (rec["ass_tray_id"], rec["comp_tray_id"], rec["time_begin"], rec["date"]) == ("3", "2", "14:30:00",
                                                                                          "2026-11-15")
    p = R.save(_proto(), result={"no": 42}, out_dir=str(tmp_path), now=NOW)
    d = json.load(open(p))
    assert p.endswith("320PLF3WDTT0155_20261115_150000.json") and d["result"] == {"no": 42}
    assert d["rows"]["proto_assembly"]["proto_name"] == "320PLF3WDTT0155"
    assert "dummy_" in R.save(_proto(base_layer_id="", stack_name=""), out_dir=str(tmp_path), now=NOW)
    last = str(tmp_path / "last.json")
    R.save_last(_proto(), path=last)
    got = R.load_last(path=last)
    assert got["operator"] == "kcowling" and got["glue_batch"] == "WI0372125_NOV12" and "stack_name" not in got


def test_db_record_tab(cfg, monkeypatch, tk_root, tmp_path):
    """The tab fills from the Assembly tab, checks, saves locally, and never sends from the
    simulator."""
    from test_jobs import _app
    from test_pickplace import _sim
    monkeypatch.setattr(R, "OUT_DIR", str(tmp_path))
    monkeypatch.setattr(R, "LAST_FORM", str(tmp_path / "last_form.json"))
    sent = []
    monkeypatch.setattr(R, "push", lambda *a, **k: sent.append(1))
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        # the date is today's from the start; the base plates are CuW and Ti only
        assert app.dbv["date"].get() == datetime.date.today().isoformat()
        assert app._db_widget_values("bp_material") == ("CuW", "Titanium")
        app.asm_type.set("Protomodule LD Full")
        app.tg_asm["use"][(1, 1)].set(False); app.tg_asm["use"][(2, 1)].set(True)     # slot 2 position 1
        app.db_fill()
        assert app.dbv["ass_type"].get() == "proto" and (app.dbv["slot"].get(), app.dbv["pos"].get()) == ("2", "1")
        rec = app._db_record()
        assert rec["position"] == rec["put_position"] == 3                     # the database's 1..4
        assert app.db_lvpos_lbl.cget("text") == "(database position 3)"
        assert app.db_base_lbl.cget("text") == "baseplate ID"
        app.dbv["ass_type"].set("module")
        assert app.db_top_lbl.cget("text") == "hexaboard ID"                  # labels follow the type
        app.dbv["ass_type"].set("proto")
        # the module label scanned on the protomodule record (operator 2026-12-12): M -> P, once complete
        app.dbv["stack_name"].set("320MLF3WDTT015")
        assert app.dbv["stack_name"].get() == "320MLF3WDTT015"
        app.dbv["stack_name"].set("320-MLF3WDTT0155")
        assert app.dbv["stack_name"].get() == "320PLF3WDTT0155"
        app.dbv["ass_type"].set("module")
        app.dbv["stack_name"].set("320MLF3WDTT0155")                          # a module keeps its M
        assert app.dbv["stack_name"].get() == "320MLF3WDTT0155"
        app.dbv["ass_type"].set("proto")                                      # and the type switch turns it
        assert app.dbv["stack_name"].get() == "320PLF3WDTT0155"
        for k, v in (("base_layer_id", "320BAFLWIH03151"), ("top_layer_id", "101253_0"),
                     ("stack_name", "320PLF3WDTT0155"), ("ass_tray_id", "2"), ("comp_tray_id", "2"),
                     ("put_id", "1"), ("operator", "kcowling"), ("glue_batch", "G1")):
            app.dbv[k].set(v)
        app.db_check()
        assert "no temperature/humidity" in app.db_info.cget("text")
        app.db_save()
        saved = [p for p in tmp_path.iterdir() if p.name.startswith("320PLF3WDTT0155_")]
        assert len(saved) == 1 and json.load(open(str(saved[0])))["record"]["operator"] == "kcowling"
        assert R.load_last()["operator"] == "kcowling"
        app.db_push()                                       # the simulator: no database, nothing sent
        assert sent == [] and "simulator" in app.db_info.cget("text")
        app.asm_last = {"type": "Module LD Full", "slot": 1, "pos": 2, "tray": "1", "comp_result": None,
                        "begin": NOW - datetime.timedelta(minutes=40), "end": NOW}
        app.db_fill()                                       # the last assembly run, with its times
        assert app.dbv["ass_type"].get() == "module" and (app.dbv["slot"].get(), app.dbv["pos"].get()) == ("1", "2")
        assert app.dbv["time_begin"].get() == "14:20:00" and app.dbv["time_end"].get() == "15:00:00"
        # chosen on the DB tab: the default of the other tabs (and theirs of this one)
        app.dbv["ass_type"].set("proto"); app.push_defaults("db", "type")
        assert (app.disp_type.get(), app.asm_type.get(), app.comp_kind.get()) == (
            "Protomodule LD Full", "Protomodule LD Full", "LD Full sensor")
        app.dbv["slot"].set("2"); app.push_defaults("db", "slot")
        app.dbv["pos"].set("2"); app.push_defaults("db", "pos")
        assert (app.pp_slot.get(), app.pp_position.get(), app.comp_slot.get()) == ("2", "2", "2")
        app.disp_type.set("Module LD Full"); app.push_defaults("disp", "type")
        assert app.dbv["ass_type"].get() == "module"
        app.tg_asm["tray"][2].set("4"); app._targets_changed("asm")        # the Run panel: slot 2's tray
        assert app._db_fields_of((2, 1))["ass_tray_id"] == "4"           # into the ticked position's record
        # the runs set the date and times: a GLUE dispense starts, Place ends
        t0 = datetime.datetime(2026, 11, 16, 9, 59, 27)
        app._db_auto(begin=t0, env={"temp_c": 16.6, "rel_hum": 39.1})
        assert (app.dbv["date"].get(), app.dbv["time_begin"].get(), app.dbv["time_end"].get()) == (
            "2026-11-16", "09:59:27", "")
        assert (app.dbv["temp_c"].get(), app.dbv["rel_hum"].get()) == ("16.6", "39.1")
        app._db_auto(end=t0 + datetime.timedelta(minutes=35))
        assert app.dbv["time_end"].get() == "10:34:27"
    finally:
        app.release_ui()
        root.destroy()


def test_db_record_per_position(cfg, monkeypatch, tk_root, tmp_path):
    """N positions in a run, N records (operator 2026-11-24): the form's slot / position pick the
    record; the IDs, name and baseplate stay with their position; a hexaboard ID read on the gantry
    goes to the position that takes that part (its slot's component tray, the same position)."""
    from test_jobs import _app
    from test_pickplace import _sim
    monkeypatch.setattr(R, "OUT_DIR", str(tmp_path))
    monkeypatch.setattr(R, "LAST_FORM", str(tmp_path / "last_form.json"))
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        app.asm_type.set("Module LD Full")
        app.tg_asm["use"][(1, 1)].set(True); app.tg_asm["use"][(2, 1)].set(True)
        app.tg_asm["ctray"][1].set("1"); app.tg_asm["ctray"][2].set("2")
        app.db_fill()
        assert app.dbv["ass_type"].get() == "module" and (app.dbv["slot"].get(), app.dbv["pos"].get()) == ("1", "1")
        app.dbv["base_layer_id"].set("320PLF3WTT0001"); app.dbv["stack_name"].set("320MLF3WTT0001")
        # the hexaboard on component tray 2 position 1 goes to slot 2 position 1 (not shown)
        app._db_hexaboard_id("320XLF4CQH00281", "2", 1)
        assert app.dbv["top_layer_id"].get() == "" and app.db_recs[(2, 1)]["top_layer_id"] == "320XLF4CQH00281"
        assert "slot 2 pos 1: top 320XLF4CQH00281" in app.db_recs_lbl.cget("text")
        app.dbv["slot"].set("2")                                          # show slot 2 pos 1
        assert app.dbv["top_layer_id"].get() == "320XLF4CQH00281" and app.dbv["base_layer_id"].get() == ""
        assert app._db_record()["position"] == 3 and app.dbv["comp_tray_id"].get() == "2"
        app.dbv["base_layer_id"].set("320PLF3WTT0002")
        app.dbv["slot"].set("1")                                          # back: slot 1 kept its own
        assert (app.dbv["base_layer_id"].get(), app.dbv["stack_name"].get(), app.dbv["top_layer_id"].get()) == (
            "320PLF3WTT0001", "320MLF3WTT0001", "")
        app._db_hexaboard_id("320XLF4CQH00099", "1", 1)                   # shown: straight into the form
        assert app.dbv["top_layer_id"].get() == "320XLF4CQH00099"
        assert app.db_recs[(2, 1)]["base_layer_id"] == "320PLF3WTT0002"
        # the measurement's own IDs fill the top layer: a hexaboard's for a module
        rec = R.from_assembly(R.new("module"), comp_result={"hexaboard_id": {"id": "320XLF4CQH00281"}})
        assert rec["top_layer_id"] == "320XLF4CQH00281"
        rec = R.from_assembly(R.new("proto"), comp_result={"sensor_id": {"id": "100296"}})
        assert rec["top_layer_id"] == "100296_0"
    finally:
        app.release_ui()
        root.destroy()


def test_a_part_id_goes_to_its_component_trays_slot():
    """2026-12-03: comp tray 2's hexaboards were read with slot 1 pos 1/2 ticked (comp tray 1), and
    each ID went into the record the DB tab showed (slot 1). A part's ID goes to the ticked position
    that takes its component tray; with none, to the slot whose component tray it is on the Run panel
    (same position); never to the record shown."""
    import logging
    from types import SimpleNamespace
    from pygantry.apps import jogcam

    class V:
        def __init__(self, v):
            self.v = v

        def get(self):
            return self.v
    tg = {"use": {(1, 1): V(True), (1, 2): V(True), (2, 1): V(False), (2, 2): V(False)},
          "tray": {1: V("1"), 2: V("2")}, "ctray": {1: V("1"), 2: V("2")},
          "thick": {k: V("1.6") for k in ((1, 1), (1, 2), (2, 1), (2, 2))},
          "si": {k: V("300") for k in ((1, 1), (1, 2), (2, 1), (2, 2))}}
    put, said = [], []
    app = SimpleNamespace(dbv={"ass_type": V("module")}, _db_key=(1, 1), tg_asm=tg, TARGETS=jogcam.JogCamApp.TARGETS,
                          say=said.append, g=SimpleNamespace(log=logging.getLogger("test")),
                          _db_put=lambda k, v: put.append((k, dict(v))))
    app._targets = lambda key, check=True: jogcam.JogCamApp._targets(app, key, check)
    part = jogcam.JogCamApp._db_part_id
    part(app, "module", "320XLF4CQH00281", "2", 1, "hexaboard ID")
    part(app, "module", "320XLF4CQH00226", "2", 2, "hexaboard ID")
    assert [k for k, _ in put] == [(2, 1), (2, 2)] and put[0][1]["comp_tray_id"] == "2"
    put.clear()
    part(app, "proto", "100296_0", "1", 1, "sensor ID")        # ticked 1:1 takes comp tray 1
    assert [k for k, _ in put] == [(1, 1)]
    put.clear()
    part(app, "module", "320XLF4CQH00281", "3", 1, "hexaboard ID")   # no slot has comp tray 3
    assert put == [] and "not put in a record" in said[-1]
