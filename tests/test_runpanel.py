"""The Run panel (operator 2026-11-25): the type, trays and positions of a run chosen once, above
the tabs; the DB record with one record per position; the webcam in the window's corner."""
import json

import pytest

from pygantry import dbrecord as R


@pytest.fixture
def app_(cfg, monkeypatch, tk_root, tmp_path):
    from test_jobs import _app
    from test_pickplace import _sim
    monkeypatch.setattr(R, "OUT_DIR", str(tmp_path))
    monkeypatch.setattr(R, "LAST_FORM", str(tmp_path / "last_form.json"))
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    yield app, root, tmp_path
    app.release_ui()
    root.destroy()


def test_one_run_panel_for_the_tabs(app_):
    app, root, tmp = app_
    # one set of fields: the Dispense / Assembly / Pick & place names are the Run panel's
    assert app.tg_asm is app.tg_disp is app.tg_run and app.asm_type is app.disp_type is app.run_type
    tabs = [app.tabs.tab(i, "text") for i in range(len(app.tabs.tabs()))]
    assert "Webcam" not in tabs and str(app.wc_view.winfo_parent()).startswith(str(app.right))
    assert not app.wc_live.get()                                  # the simulator: no live webcam by default
    tg = app.tg_run
    app.run_type.set("Protomodule LD Full"); app._run_type_changed()
    tg["use"][(1, 1)].set(True); tg["use"][(2, 1)].set(True)
    tg["tray"][2].set("4"); tg["ctray"][2].set("2")
    tg["thick"][(2, 1)].delete(0, "end"); tg["thick"][(2, 1)].insert(0, "1.62")
    app._targets_changed("run", (2, 1))
    # now working on slot 2 position 1: Pick & place, the measurement tabs and the DB form follow
    app.pp_slot.set("2"); app._run_now_changed("slot")
    assert (app.pp_tray.get(), app.pp_thick.get()) == ("4", "1.62")
    assert "slot 2, position 1, assembly tray 4, thickness 1.62 mm" in app.pp_where.cget("text")
    assert (app.tray.get(), app.comp_kind.get(), app.comp_tray.get(), app.comp_slot.get()) == (
        "4", "LD Full sensor", "2", "1")
    assert (app.dbv["slot"].get(), app.dbv["pos"].get()) == ("2", "1")
    # each ticked position's record has its trays (the form shows slot 2 pos 1's)
    assert app.dbv["ass_tray_id"].get() == "4" and app.dbv["comp_tray_id"].get() == "2"
    # Dispense checks no component tray, Assembly does
    tg["ctray"][1].set("")
    assert len(app._targets("disp")) == 2
    with pytest.raises(Exception):
        app._targets("asm")
    # hidden: one line says what the run is
    app._run_toggle()
    assert not app.run_body.winfo_manager() and "slot 2 (tray 4, component tray 2): pos 1 1.62 mm" in app.run_sum.cget("text")
    app._run_toggle()
    assert app.run_body.winfo_manager()


def test_the_run_is_kept_for_the_next_start(app_, monkeypatch):
    app, root, tmp = app_
    monkeypatch.setattr(app, "RUN_FILE", str(tmp / "run.json"))
    monkeypatch.setattr(app.g, "is_simulated", False)             # only the real gantry keeps it
    tg = app.tg_run
    app.run_type.set("Module LD Full")
    tg["use"][(1, 1)].set(False); tg["use"][(1, 2)].set(True); tg["tray"][1].set("3")
    tg["thick"][(1, 2)].delete(0, "end"); tg["thick"][(1, 2)].insert(0, "3.1")
    app.pp_position.set("2")
    app._targets_changed("run")
    d = json.load(open(str(tmp / "run.json")))
    assert d["type"] == "Module LD Full" and d["now"] == ["1", "2"] and d["positions"]["1:2"]["use"]
    # a new start: cleared, then loaded
    tg["use"][(1, 2)].set(False); tg["thick"][(1, 2)].delete(0, "end"); app.pp_position.set("1")
    app.run_type.set("Protomodule LD Full")
    monkeypatch.setattr(app, "push_defaults", lambda *a, **k: None)
    app._run_load()
    assert app.run_type.get() == "Module LD Full" and tg["use"][(1, 2)].get() and not tg["use"][(1, 1)].get()
    assert (tg["thick"][(1, 2)].get(), app.pp_position.get(), tg["tray"][1].get()) == ("3.1", "2", "3")


def test_db_records_per_position_and_actions_on_all(app_, monkeypatch):
    app, root, tmp = app_
    sent = []
    monkeypatch.setattr(R, "push", lambda *a, **k: sent.append(1))
    tg = app.tg_run
    app.run_type.set("Protomodule LD Full"); app._run_type_changed()
    tg["use"][(1, 1)].set(True); tg["use"][(2, 1)].set(True); tg["use"][(1, 2)].set(False)
    app._targets_changed("run")
    assert all(b.winfo_manager() for b in app.db_pos_btns.values())   # every position's record button ...
    grey = [k for k, b in app.db_pos_btns.items() if b.page_state == "off"]
    assert grey == [(1, 2), (2, 2)]                               # ... grey when not in the run
    for k, (base, top, name) in (((1, 1), ("320BAFLWIH03151", "101251_0", "320PLF3WDTT0155")),
                                 ((2, 1), ("320BAFLWIH03152", "101375_0", "320PLF3WDTT0156"))):
        app.db_posvar.set("%d:%d" % k); app._db_pick()
        assert app._db_key == k
        for f, v in (("base_layer_id", base), ("top_layer_id", top), ("stack_name", name), ("put_id", str(k[0]))):
            app.dbv[f].set(v)                                     # (the PUT ID is the position's own)
    for f, v in (("operator", "kcowling"), ("glue_batch", "G1")):
        app.dbv[f].set(v)
    app._db_status()
    assert chr(0x2713) in str(app.db_pos_btns[(1, 1)].cget("text"))   # IDs and name in: checked
    recs = dict(app._db_records())
    assert recs[(1, 1)]["stack_name"] == "320PLF3WDTT0155" and recs[(2, 1)]["position"] == 3
    assert recs[(1, 1)]["operator"] == recs[(2, 1)]["operator"] == "kcowling"   # the run's own fields
    app.db_check()
    assert "slot 1 pos 1: " in app.db_info.cget("text") and "slot 2 pos 1: " in app.db_info.cget("text")
    app.db_save()
    names = sorted(p.name.split("_")[0] for p in tmp.iterdir() if p.name.startswith("320PLF3WDTT015"))
    assert names == ["320PLF3WDTT0155", "320PLF3WDTT0156"]
    app.db_push()                                                 # the simulator: no database
    assert sent == [] and "simulator" in app.db_info.cget("text")
    # an error in one record: nothing is sent, the record is named
    app.db_posvar.set("2:1"); app._db_pick(); app.dbv["stack_name"].set("bad-name")
    app.db_push()
    assert sent == [] and "slot 2 pos 1: ERROR" in app.db_info.cget("text") and "nothing sent" in app.db_info.cget("text")


def test_component_and_tray_pages_per_position(app_):
    """Operator 2026-11-25: the Component tab has a page per assembly position (as the DB
    record's), the Assembly tray tab one per table slot; positions not in the run are grey; an
    automatic run's fiducial is shown in the Fiducials box (the microscope view's guide)."""
    app, root, tmp = app_
    tg = app.tg_run
    app.run_type.set("Module LD Full"); app._run_type_changed()
    tg["use"][(1, 1)].set(True); tg["use"][(2, 2)].set(True); tg["use"][(1, 2)].set(False); tg["use"][(2, 1)].set(False)
    tg["tray"][1].set("3"); tg["tray"][2].set("4"); tg["ctray"][1].set("1"); tg["ctray"][2].set("2")
    app._targets_changed("run")
    grey = sorted(k for k, b in app.comp_page_btns.items() if b.page_state == "off")
    assert grey == [(1, 2), (2, 1)]
    app._comp_pick((2, 2))
    assert (app.comp_kind.get(), app.comp_tray.get(), app.comp_slot.get()) == ("LD Full hexaboard", "2", "2")
    assert app.comp_page.get() == "2:2"
    app.comp_slot.set("1"); app.show_comp(quiet=True)          # chosen by hand: its page follows
    assert app.comp_page.get() == "2:1"
    app._tray_pick(2)
    assert app.tray.get() == "4" and app.tray_page.get() == "2"
    assert "tray 4" in str(app.tray_page_btns[2].cget("text"))
    tg["use"][(2, 2)].set(False); app._targets_changed("run")  # no position of slot 2 in the run: grey
    assert app.tray_page_btns[2].page_state == "off" and app.tray_page_btns[1].page_state in ("todo", "done")
    # a run shows its fiducial in the Fiducials box (the guide circle on the microscope view)
    app.feature.set("LD Sensor Fiducial")
    app._show_run_feature("Hexaboard FD")
    app._process_ui_calls()
    assert app.feature.get() == "Hexaboard FD"


def test_layout_ids_and_measure_buttons(app_):
    """Operator 2026-12-04: no button text cut off; U in the jog grid and the go-to in one row; the
    Component tab's measure buttons by what they measure (every position: the positions' row; this
    part: next to the part) and the part's ID shown; the glue status on the Dispense tab only."""
    import tkinter as tk
    import tkinter.font as tkf
    from tkinter import ttk
    from pygantry import components
    app, root, tmp = app_
    zero = tkf.nametofont("TkDefaultFont").measure("0")
    cut = []

    def walk(w):
        for c in w.winfo_children():
            if isinstance(c, ttk.Button):
                wd = str(c.cget("width"))
                if wd.lstrip("-").isdigit() and int(wd) > 0 and \
                        tkf.nametofont("TkDefaultFont").measure(str(c.cget("text"))) > int(wd) * zero:
                    cut.append(str(c.cget("text")))
            walk(c)
    walk(app.right)
    assert cut == [], cut

    def button(text):
        found = []

        def find(w):
            for c in w.winfo_children():
                if isinstance(c, (ttk.Button, tk.Button)) and str(c.cget("text")) == text:
                    found.append(c)
                find(c)
        find(app.right)
        assert found, text
        return found
    assert button("U +")[0].master is button("U " + chr(0x2212))[0].master            # U in the jog grid
    assert button("Go")[0].master is button("Go U")[0].master                        # one go-to row
    assert button("Measure all positions (Run panel)")[0].master is app.comp_page_btns[(1, 1)].master
    assert button("Measure all trays (Run panel)")[0].master is app.tray_page_btns[1].master
    assert {b.master for b in button("Measure all (auto)")} == {app.comp_kind.master, app.tray.master}
    assert not hasattr(app, "asm_glue_lbls") and not hasattr(app, "asm_clock")
    # the part's ID: none yet; its last record's (with its time); the one measured now
    app.run_type.set("Module LD Full"); app._run_type_changed()
    app.tg_run["ctray"][1].set("1")
    app._comp_pick((1, 1))
    s = app._comp_session()
    app._show_comp_records()
    assert app.comp_id_lbl.cget("text") == "none yet (not measured in this session)"     # its box says "ID"
    names = components.TYPES["LD Full hexaboard"]["names"]
    rec = {"kind": "LD Full hexaboard", "time": "2026-12-04T02:16:38", "measured": {n: [1.0, 2.0, 63.5] for n in names},
           "hexaboard_id": {"id": "320XLF4CQH00226"}}
    path = components.last_file("1", "LD Full hexaboard", 0)
    import os
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(rec, f)
    s.id_last_text = None
    app._show_comp_records()
    assert app.comp_id_lbl.cget("text") == "last 320XLF4CQH00226  (2026-12-04 02:16; not measured in this session)"
    s.result = {"kind": "LD Full hexaboard", "hexaboard_id": {"id": "320XLF4CQH00080"}}
    assert app._comp_id_text(s) == "rec  320XLF4CQH00080"
    s.result = {"kind": "LD Full hexaboard"}
    assert app._comp_id_text(s) == "not read yet"
    s.result = None


def test_status_boxes_and_the_run_type(app_):
    """Operator 2026-12-04: the axes in boxes at the top left; the fiducials and the part's ID in
    the positions' boxes (green recorded, flashing green measured now, orange the run waits for
    help with it, blue to do, grey no part); the run type sets the Component tab's part, after a
    restart too (the last run loaded, then push_defaults("pp"))."""
    app, root, tmp = app_
    app.run_type.set("Module LD Full")
    app.comp_kind.set("LD Full sensor")
    app.push_defaults("pp")                                        # as _run_load after a restart
    assert app.comp_kind.get() == "LD Full hexaboard"
    app.run_type.set("Protomodule LD Full"); app._run_type_changed()
    assert app.comp_kind.get() == "LD Full sensor"
    # the axes
    app._update_status()
    p = app.g.positions()
    for k in "xyzu":
        assert app.axis_box[k][0].cget("text") == "%.4f" % p[k]
    # the fiducials' and the ID's boxes
    app.run_type.set("Module LD Full"); app._run_type_changed()
    app.tg_run["ctray"][1].set("1")
    app._comp_pick((1, 1))
    s = app._comp_session()
    names = list(s.NAMES)
    chips = {n: chip for (chip, _), n in zip(app.comp_rows, names)}
    app._show_comp_records()
    assert {n: c.page_state for n, c in chips.items()} == {n: "todo" for n in names}
    assert app.comp_id_chip.page_state == "todo"
    s.measured[names[0]] = list(s.last[names[0]])[:3]
    app.measuring, s.now_fid = s, names[1]
    app._show_comp_records()
    assert chips[names[0]].page_state == "done" and chips[names[0]].cget("text") == names[0] + "  " + chr(0x2713)
    assert chips[names[0]].cget("bg") == app.GLUE_COLOURS["done"][0]
    assert chips[names[1]].page_state in ("busy", "busy_off") and chips[names[2]].page_state == "todo"
    app.measuring = None
    app.help_ctx, app.op_waiting = {"session": s, "fiducial": names[2]}, True     # the run asks for help
    app._show_comp_records()
    assert chips[names[2]].page_state == "stopped" and chips[names[1]].page_state == "todo"
    app.help_ctx, app.op_waiting = None, False
    s.result = {"kind": "LD Full hexaboard", "hexaboard_id": {"id": "320XLF4CQH00080"}}
    app._show_comp_records()
    assert app.comp_id_chip.page_state == "done"
    s.result = None
    # the assembly tray's TF / BF: the same boxes
    t = app._tray_session()
    app.session = t
    t.measured["TF"] = list(t.last["TF"])[:3]
    app._show_tray_records()
    assert app.tray_chips["TF"].page_state == "done" and app.tray_chips["BF"].page_state == "todo"
    app.session = None
    app._show_tray_records()
    assert app.tray_chips["TF"].page_state == "off"


def test_trays_measured_slot_1_first():
    """Operator 2026-12-06: the assembly trays are measured left to right (slot 1's first), whatever
    their numbers (it was by tray number: tray 2 on slot 2 went before tray 3 on slot 1)."""
    from pygantry.apps.jogcam import JogCamApp
    targets = [{"slot": 2, "pos": 1, "tray": "2"}, {"slot": 1, "pos": 2, "tray": "3"},
               {"slot": 1, "pos": 1, "tray": "3"}, {"slot": 2, "pos": 2, "tray": "2"}]
    assert JogCamApp._trays_by_slot(targets) == ["3", "2"]
    assert JogCamApp._trays_by_slot(targets[:1]) == ["2"]


def test_glue_picture_folder_name():
    """The glue pictures' folder (2026-12-06): the DB record's name, else a module's protomodule name
    with P -> M, else the part's ID read when measuring, else slot/pos."""
    from pygantry.apps.jogcam import JogCamApp
    name = JogCamApp._glue_pic_name
    ids = {(1, 1): {"stack_name": "320-MLF3WDTT0007", "base_layer_id": "", "top_layer_id": ""},
           (1, 2): {"stack_name": "", "base_layer_id": "320PLF3WDTT0009", "top_layer_id": ""}}
    hb = {"hexaboard_id": {"id": "320XLF4CQH00281"}}
    assert name("Module LD Full", (1, 1), ids, hb) == ("320MLF3WDTT0007", "DB record name")
    assert name("Module LD Full", (1, 2), ids, hb) == ("320MLF3WDTT0009", "protomodule name P -> M")
    assert name("Module LD Full", (2, 1), ids, hb) == ("hexaboard_320XLF4CQH00281", "part ID read when measuring")
    assert name("Protomodule LD Full", (1, 2), ids, {"sensor_id": {"id": "101276"}}) == (
        "sensor_101276", "part ID read when measuring")
    assert name("Protomodule LD Full", (2, 2), None, None) == ("slot2_pos2", "no ID yet")
