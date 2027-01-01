"""使用範囲書（UsageScope）の金額・期限の欄の検証。負の値や真偽値・小数の金額は作る時点で断る。"""
import pytest

from robot_ledger.inspection_ledger import UsageScope

BASE = dict(cell_id="cell", thresholds="th:x", price_per_inspection=100, refund_per_miss=1000, refund_per_overkill=100)


def make(**kw):
    return UsageScope(**{**BASE, **kw})


def test_正しい値は通り_0円や期限0秒も認める():
    make()
    make(price_per_inspection=0, refund_per_miss=0, refund_per_overkill=0, claim_window_s=0.0)


@pytest.mark.parametrize("name", ["price_per_inspection", "refund_per_miss", "refund_per_overkill"])
@pytest.mark.parametrize("bad", [-1, 1.5, True, "100", None])
def test_金額の欄は0以上の整数だけ(name, bad):
    with pytest.raises(ValueError, match=name):
        make(**{name: bad})


@pytest.mark.parametrize("bad", [-1.0, float("nan"), None])
def test_申し立ての期限は負やNaNを断る(bad):
    with pytest.raises((ValueError, TypeError)):
        make(claim_window_s=bad)


def test_保存して読み直しても同じ指紋():
    s = make(claim_window_s=3600.0)
    assert UsageScope.from_dict(s.to_dict()).fingerprint() == s.fingerprint()
