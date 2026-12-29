"""検査の台帳の入口の端の場合: 検査1件の書式・範囲外の見分け・しきい値の版・使用範囲書の書式・鍵の一覧の保存。"""
import json

import pytest

from robot_ledger.inspection_ledger import (
    TrustedKeys, UsageScope, inspection_record, is_in_range, route_by_scope, thresholds_version,
)
from robot_ledger.ledger import RobotIdentity

IMG = "ab" * 32
TH = thresholds_version({"t_ok": 3.0, "t_ng": 9.0})


def _scope(**kw):
    return UsageScope("cell", TH, price_per_inspection=100, refund_per_miss=1000, refund_per_overkill=100, **kw)


def _rec(part="nut_M6", face="top", verdict="OK", reason="clean"):
    return inspection_record(part, face, verdict, 1.0, reason, TH, IMG)


@pytest.mark.parametrize("reason,expected", [
    ("clean", True), ("defect", True), ("uncertain", True),
    ("out_of_range:gain", False), ("out_of_range", False), ("shape", False), ("no_part", False),
    ("shapes", True),  # 完全一致の理由だけが範囲外（前方一致ではない）
])
def test_is_in_range(reason, expected):
    assert is_in_range(reason) is expected


def test_thresholds_version_is_stable_and_changes_with_content():
    a = thresholds_version({"t_ok": 3.0, "t_ng": 9.0})
    assert a == thresholds_version({"t_ng": 9.0, "t_ok": 3.0})  # 並べ方は関係ない
    assert a != thresholds_version({"t_ok": 3.0, "t_ng": 9.5})  # 学び直すと版が変わる
    assert a.startswith("th:") and len(a) == len("th:") + 16


def test_inspection_record_rejects_bad_input():
    with pytest.raises(ValueError, match="判定"):
        _rec(verdict="ok")  # 小文字・未知の判定
    for bad in ("", "ab" * 31, "AB" * 32, "zz" * 32):  # 短い・大文字・16進でない
        with pytest.raises(ValueError, match="SHA-256"):
            inspection_record("nut_M6", "top", "OK", 1.0, "clean", TH, bad)
    for verdict in ("OK", "NG"):  # 範囲外は必ず保留
        with pytest.raises(ValueError, match="範囲外"):
            _rec(verdict=verdict, reason="out_of_range:gain")
    assert _rec(verdict="HOLD", reason="no_part")["in_range"] is False


def test_inspection_record_rounds_score_and_keeps_optional_fields():
    r = inspection_record("nut_M6", "top", "NG", 2.34567, "defect", TH, IMG, defect_type="scratch", shot=7)
    assert r["score"] == 2.35 and r["defect_type"] == "scratch" and r["shot"] == 7 and r["in_range"] is True
    assert "truth" not in r and "label" not in r  # 正解はセルにはわからないので入れない


def test_usage_scope_rejects_bad_contrast_and_faces():
    for bad in (0.0, -0.1, 1.01):
        with pytest.raises(ValueError, match="濃さ"):
            _scope(min_contrast=bad)
    assert _scope(min_contrast=1.0).min_contrast == 1.0  # 上の端は含む
    with pytest.raises(ValueError, match="部品/面"):
        _scope(human_faces=["tip_end"])


def test_human_faces_win_over_auto_faces():
    s = _scope(auto_faces=["bolt_*/*"], human_faces=["bolt_*/tip_end"])
    assert s.face_mode("bolt_M6x30", "tip_end") == "human"
    assert s.face_mode("bolt_M6x30", "head_end") == "auto"
    assert s.face_mode("nut_M6", "top") == "human"  # auto_faces に書いていない部品は人へ
    # auto_faces が空で human_faces だけなら、書いた面以外はすべて AI
    only_human = _scope(human_faces=["nut_*/side"])
    assert only_human.face_mode("nut_M6", "side") == "human" and only_human.face_mode("nut_M6", "top") == "auto"


def test_promises_boundaries():
    assert _scope().promises(None) is True and _scope().promises(0.0) is True  # 約束の濃さがなければすべて約束
    s = _scope(min_contrast=0.2)
    assert s.promises(0.2) is True and s.promises(0.19) is False and s.promises(None) is False


def test_route_by_scope_leaves_auto_and_out_of_range_untouched():
    s = _scope(auto_faces=["nut_*/top"])
    auto = _rec(face="top")
    assert route_by_scope(auto, s) is auto
    out = _rec(face="side", verdict="HOLD", reason="out_of_range:gain")
    assert route_by_scope(out, s) is out  # 範囲外は人に回す面でも影を作らない
    moved = _rec(face="side", verdict="NG", reason="defect")
    r = route_by_scope(moved, s)
    assert (r["verdict"], r["reason"], r["ai_verdict"], r["ai_reason"]) == ("HOLD", "scope:face", "NG", "defect")
    assert moved["verdict"] == "NG"  # 元の記録は書き換えない


def test_scope_from_dict_without_fingerprint_and_unknown_field():
    s = _scope(version="v2", min_contrast=0.3)
    d = s.to_dict()
    d.pop("fingerprint")
    assert UsageScope.from_dict(d) == s  # 指紋が書いてなければ確かめずに読む
    with pytest.raises(TypeError):
        UsageScope.from_dict({**d, "unknown": 1})


def test_trusted_keys_save_load_round_trip(tmp_path):
    cell, factory = RobotIdentity.generate(), RobotIdentity.generate()
    keys = TrustedKeys(cell.public_key_hex, factory.public_key_hex)
    path = tmp_path / "sub" / "keys.json"  # 親フォルダがなくても作る
    keys.save(path)
    assert TrustedKeys.load(path) == keys
    doc = json.loads(path.read_text(encoding="utf-8"))
    assert doc["cell"]["id"] == cell.robot_id and doc["factory"]["id"] == factory.robot_id
    assert "private" not in path.read_text(encoding="utf-8").lower()
