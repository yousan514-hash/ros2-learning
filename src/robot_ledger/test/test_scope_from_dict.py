"""使用範囲書を読む（from_dict）: 知らない欄・足りない欄・型の違いを、分かる言葉で断る。"""
import pytest

from robot_ledger.billing import LedgerInvalid
from robot_ledger.inspection_ledger import UsageScope


def _scope():
    return UsageScope(cell_id="cell-a", thresholds="t1", price_per_inspection=10,
                      refund_per_miss=100, refund_per_overkill=20)


def test_round_trip():
    s = _scope()
    assert UsageScope.from_dict(s.to_dict()) == s


def test_unknown_field_is_named():
    d = _scope().to_dict() | {"price_per_inspecton": 5}
    with pytest.raises(LedgerInvalid, match="price_per_inspecton"):
        UsageScope.from_dict(d)


def test_several_unknown_fields_are_all_named():
    d = _scope().to_dict() | {"zzz": 1, "aaa": 2}
    with pytest.raises(LedgerInvalid, match="aaa, zzz"):
        UsageScope.from_dict(d)


def test_missing_required_field_is_named():
    d = _scope().to_dict()
    del d["refund_per_miss"]
    del d["fingerprint"]
    with pytest.raises(LedgerInvalid, match="refund_per_miss"):
        UsageScope.from_dict(d)


def test_not_a_dict():
    with pytest.raises(LedgerInvalid, match="dict"):
        UsageScope.from_dict(["cell-a"])


def test_optional_fields_can_be_left_out():
    d = {"cell_id": "c", "thresholds": "t", "price_per_inspection": 1,
         "refund_per_miss": 2, "refund_per_overkill": 3}
    assert UsageScope.from_dict(d).claim_window_s == 30 * 24 * 3600.0


def test_tampered_value_still_detected_by_fingerprint():
    d = _scope().to_dict()
    d["price_per_inspection"] = 11
    with pytest.raises(LedgerInvalid, match="指紋"):
        UsageScope.from_dict(d)
