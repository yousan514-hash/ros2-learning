"""請求（make_bill）の端の場合のテスト。数える・数えないの境目と、台帳が正しくないときの拒否を固める。"""
import pytest

from robot_ledger.billing import Contract, LedgerInvalid, make_bill
from robot_ledger.ledger import Ledger, RobotIdentity


@pytest.fixture
def robot():
    return RobotIdentity.generate()


def contract(robot, price=100, max_error=0.05):
    return Contract(robot.public_key_hex, price_per_task=price, max_error=max_error)


def ledger_with(robot, tasks):
    """tasks は task_done の data の一覧。"""
    led = Ledger()
    led.append(robot, "session_start", {}, t=0.0)
    for i, data in enumerate(tasks, start=1):
        led.append(robot, "task_done", data, t=float(i))
    led.append(robot, "session_end", {}, t=100.0)
    return led


def test_error_equal_to_limit_is_counted(robot):
    bill = make_bill(ledger_with(robot, [{"point": 1, "error": 0.05}]), contract(robot))
    assert (bill.counted, bill.excluded, bill.amount) == (1, 0, 100)


def test_error_just_over_limit_is_excluded(robot):
    bill = make_bill(ledger_with(robot, [{"point": 1, "error": 0.0500001}]), contract(robot))
    assert (bill.counted, bill.excluded, bill.amount) == (0, 1, 0)


def test_task_without_error_is_excluded(robot):
    """誤差が書かれていない仕事は、使用範囲の中と言えないので数えない。"""
    bill = make_bill(ledger_with(robot, [{"point": 1}]), contract(robot))
    assert (bill.counted, bill.excluded) == (0, 1)


def test_nan_error_is_excluded(robot):
    bill = make_bill(ledger_with(robot, [{"point": 1, "error": float("nan")}]), contract(robot))
    assert (bill.counted, bill.excluded) == (0, 1)


def test_empty_ledger_bills_zero(robot):
    bill = make_bill(Ledger(), contract(robot))
    assert (bill.counted, bill.excluded, bill.amount, bill.lines) == (0, 0, 0, [])


def test_only_task_done_events_are_billed(robot):
    led = Ledger()
    led.append(robot, "session_start", {}, t=0.0)
    led.append(robot, "task_failed", {"point": 1, "error": 0.0}, t=1.0)
    led.append(robot, "task_done", {"point": 2, "error": 0.01}, t=2.0)
    bill = make_bill(led, contract(robot))
    assert (bill.counted, bill.excluded) == (1, 0)
    assert len(bill.lines) == 1


def test_amount_is_count_times_price(robot):
    tasks = [{"point": i, "error": 0.01} for i in range(1, 8)] + [{"point": 8, "error": 0.2}]
    bill = make_bill(ledger_with(robot, tasks), contract(robot, price=250))
    assert (bill.counted, bill.excluded, bill.amount) == (7, 1, 1750)


def test_zero_price_bills_zero_but_still_counts(robot):
    bill = make_bill(ledger_with(robot, [{"point": 1, "error": 0.0}]), contract(robot, price=0))
    assert (bill.counted, bill.amount) == (1, 0)


def test_lines_say_counted_or_out_of_scope(robot):
    bill = make_bill(ledger_with(robot, [{"point": 1, "error": 0.01}, {"point": 2, "error": 0.9}]), contract(robot))
    assert "数える" in bill.lines[0] and "点1" in bill.lines[0]
    assert "使用範囲の外" in bill.lines[1] and "点2" in bill.lines[1]


def test_ledger_signed_by_other_key_is_refused_even_if_empty_of_tasks(robot):
    other = RobotIdentity.generate()
    with pytest.raises(LedgerInvalid) as ei:
        make_bill(ledger_with(other, []), contract(robot))
    assert ei.value.problems


def test_tampered_ledger_is_refused_before_counting(robot):
    led = ledger_with(robot, [{"point": 1, "error": 0.9}])
    led.entries[1].data["error"] = 0.0
    with pytest.raises(LedgerInvalid):
        make_bill(led, contract(robot))
