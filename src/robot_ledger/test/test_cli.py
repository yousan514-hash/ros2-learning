"""コマンド（ledger_verify / ledger_bill）のテスト。終了コードと出力で、使い方の間違いや偽の台帳を見抜けるかを確かめる。"""
import pytest

from robot_ledger.cli import bill_main, verify_main
from robot_ledger.ledger import Ledger, RobotIdentity


@pytest.fixture
def robot():
    return RobotIdentity.generate()


def write_ledger(path, ident, errors=(0.01, 0.04, 0.09)):
    led = Ledger()
    led.append(ident, "session_start", {"points": len(errors)}, t=0.0)
    for i, err in enumerate(errors, start=1):
        led.append(ident, "task_done", {"point": i, "error": err}, t=float(i))
    led.append(ident, "session_end", {"tasks": len(errors)}, t=10.0)
    led.save(path)
    return led


def test_verify_ok(tmp_path, robot, capsys):
    p = tmp_path / "a.jsonl"
    write_ledger(p, robot)
    assert verify_main([str(p), "--pubkey", robot.public_key_hex]) == 0
    assert "OK" in capsys.readouterr().out


def test_verify_without_key_warns_but_passes(tmp_path, robot, capsys):
    p = tmp_path / "a.jsonl"
    write_ledger(p, robot)
    assert verify_main([str(p)]) == 0
    assert "注意" in capsys.readouterr().out


def test_verify_empty_ledger_fails(tmp_path, capsys):
    p = tmp_path / "empty.jsonl"
    p.write_text("", encoding="utf-8")
    assert verify_main([str(p)]) == 1
    assert "空" in capsys.readouterr().out


def test_verify_detects_forged_ledger_with_pubkey_file(tmp_path, robot, capsys):
    """別の鍵で作った偽の台帳は、登録された公開鍵のファイルと比べて NG になる。"""
    attacker = RobotIdentity.generate()
    p = tmp_path / "fake.jsonl"
    write_ledger(p, attacker)
    pub = tmp_path / "robot.pub"
    pub.write_text(robot.public_key_hex + "\n", encoding="utf-8")
    assert verify_main([str(p), "--pubkey-file", str(pub)]) == 1
    assert "NG" in capsys.readouterr().out


def test_verify_detects_edited_line(tmp_path, robot, capsys):
    p = tmp_path / "a.jsonl"
    write_ledger(p, robot)
    p.write_text(p.read_text(encoding="utf-8").replace("0.09", "0.001"), encoding="utf-8")
    assert verify_main([str(p), "--pubkey", robot.public_key_hex]) == 1
    assert "書き換え" in capsys.readouterr().out


def test_bill_counts_only_inside_scope(tmp_path, robot, capsys):
    p = tmp_path / "a.jsonl"
    write_ledger(p, robot)  # 誤差 0.01・0.04 は範囲の中、0.09 は外
    code = bill_main([str(p), "--pubkey", robot.public_key_hex, "--price", "100", "--max-error", "0.05"])
    out = capsys.readouterr().out
    assert code == 0
    assert "数えた 2 件 / 範囲の外 1 件 / 請求 200 円" in out


def test_bill_requires_pubkey(tmp_path, robot, capsys):
    p = tmp_path / "a.jsonl"
    write_ledger(p, robot)
    assert bill_main([str(p)]) == 2
    assert "公開鍵が必要" in capsys.readouterr().out


def test_bill_refuses_forged_ledger(tmp_path, robot, capsys):
    p = tmp_path / "fake.jsonl"
    write_ledger(p, RobotIdentity.generate(), errors=(0.0,) * 5)
    assert bill_main([str(p), "--pubkey", robot.public_key_hex]) == 1
    assert "請求できません" in capsys.readouterr().out
