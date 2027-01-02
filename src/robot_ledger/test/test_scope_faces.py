"""使用範囲書の「面の振り分け」と「約束する濃さ」の端の場合（face_mode / route_by_scope / promises）。"""
import pytest

from robot_ledger.inspection_ledger import UsageScope, inspection_record, route_by_scope

TH = "th-test"
IMG = "a" * 64


def _scope(**kw) -> UsageScope:
    base = dict(cell_id="cell-A", thresholds=TH, price_per_inspection=100,
                refund_per_miss=1000, refund_per_overkill=100)
    return UsageScope(**(base | kw))


def test_human_faces_win_over_auto_faces_when_they_overlap():
    s = _scope(auto_faces=["bolt_*/*"], human_faces=["bolt_*/tip_end"])
    assert s.face_mode("bolt_M6x30", "head_end") == "auto"
    assert s.face_mode("bolt_M6x30", "tip_end") == "human"  # 両方に当たれば人へ


def test_human_faces_only_sends_just_those_faces_to_human():
    s = _scope(human_faces=["nut_*/side"])  # auto_faces が空 = ほかはすべて AI
    assert s.face_mode("nut_M6", "side") == "human"
    assert s.face_mode("nut_M6", "top") == "auto"
    assert s.face_mode("washer_M6", "side") == "auto"


def test_face_patterns_are_case_sensitive_and_match_the_whole_key():
    s = _scope(auto_faces=["bolt_*/head_end"])
    assert s.face_mode("Bolt_M6x30", "head_end") == "human"   # 大文字小文字は区別する
    assert s.face_mode("bolt_M6x30", "head_end2") == "human"  # 前方一致ではなく全体が合うこと
    assert s.face_mode("bolt_M6x30", "head_end") == "auto"


def test_face_order_and_duplicates_do_not_change_the_fingerprint():
    a = _scope(auto_faces=["nut_*/top", "bolt_*/head_end"], human_faces=["nut_*/side"])
    b = _scope(auto_faces=["bolt_*/head_end", "nut_*/top", "nut_*/top"], human_faces=["nut_*/side", "nut_*/side"])
    assert a.fingerprint() == b.fingerprint()
    assert b.auto_faces == ["bolt_*/head_end", "nut_*/top"]


def test_human_faces_pattern_without_slash_is_refused():
    with pytest.raises(ValueError, match="部品/面"):
        _scope(human_faces=["tip_end"])


def test_min_contrast_boundaries():
    assert _scope(min_contrast=1.0).promises(1.0)  # 上限の 1 は書ける
    with pytest.raises(ValueError):
        _scope(min_contrast=1.01)
    with pytest.raises(ValueError):
        _scope(min_contrast=-0.1)
    s = _scope(min_contrast=0.2)
    assert s.promises(0.2) and s.promises(0.9)      # ちょうど境は約束の内
    assert not s.promises(0.1999) and not s.promises(None)
    assert _scope().promises(None) and _scope().promises(0.0)  # 約束の濃さなし = すべて約束


def test_route_by_scope_leaves_auto_and_out_of_range_records_untouched():
    s = _scope(auto_faces=["bolt_*/head_end"])
    ok = inspection_record("bolt_M6x30", "head_end", "OK", 1.0, "clean", TH, IMG)
    assert route_by_scope(ok, s) is ok
    out = inspection_record("nut_M6", "side", "HOLD", 0.0, "out_of_range:gain", TH, IMG)
    assert route_by_scope(out, s) is out  # 範囲外はもともと保留なので影を残さない


def test_route_by_scope_keeps_ai_verdict_as_shadow_and_does_not_mutate_input():
    s = _scope(auto_faces=["bolt_*/head_end"])
    rec = inspection_record("nut_M6", "side", "NG", 1.0, "defect", TH, IMG)
    before = dict(rec)
    routed = route_by_scope(rec, s)
    assert rec == before  # 元の記録は書き換えない
    assert (routed["verdict"], routed["reason"]) == ("HOLD", "scope:face")
    assert (routed["ai_verdict"], routed["ai_reason"]) == ("NG", "defect")
    assert route_by_scope(routed, s)["ai_verdict"] == "NG"  # 2 回通しても影は上書きされない
