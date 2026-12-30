"""台帳の芯（鍵・署名・鎖・ファイル）の端の場合のテスト。"""
import copy
import json

import pytest

from robot_ledger.ledger import (
    GENESIS,
    Entry,
    Ledger,
    RobotIdentity,
    canonical,
    robot_id_from_public_key,
    sha256_hex,
    verify_signature,
)


@pytest.fixture
def robot():
    return RobotIdentity.generate()


def three(robot):
    led = Ledger()
    for i in range(3):
        led.append(robot, "task_done", {"point": i}, t=float(i))
    return led


def test_canonical_ignores_key_order_and_keeps_japanese():
    assert canonical({"b": 1, "a": 2}) == canonical({"a": 2, "b": 1})
    assert "検査".encode("utf-8") in canonical({"x": "検査"})
    assert b" " not in canonical({"a": [1, 2]})


def test_robot_id_is_stable_and_differs_per_key():
    a, b = RobotIdentity.generate(), RobotIdentity.generate()
    assert a.robot_id == robot_id_from_public_key(a.public_key_hex)
    assert a.robot_id.startswith("robot:") and len(a.robot_id) == len("robot:") + 16
    assert a.robot_id != b.robot_id


def test_empty_ledger_head_is_genesis_and_verifies():
    led = Ledger()
    assert led.head == GENESIS
    assert led.verify() == []


def test_verify_signature_rejects_garbage_without_raising(robot):
    sig = robot.sign(b"hello")
    assert verify_signature(robot.public_key_hex, b"hello", sig)
    assert not verify_signature(robot.public_key_hex, b"hellO", sig)
    assert not verify_signature(robot.public_key_hex, b"hello", "zz")  # 16進でない
    assert not verify_signature("zz", b"hello", sig)  # 公開鍵が16進でない
    assert not verify_signature("ab" * 5, b"hello", sig)  # 公開鍵の長さが違う
    assert not verify_signature(robot.public_key_hex, b"hello", sig[:-2])  # 署名が短い


def test_other_robots_signature_is_rejected(robot):
    other = RobotIdentity.generate()
    assert not verify_signature(robot.public_key_hex, b"x", other.sign(b"x"))


def test_swapped_entries_are_detected(robot):
    led = three(robot)
    led.entries[1], led.entries[2] = led.entries[2], led.entries[1]
    problems = led.verify(trusted_public_key=robot.public_key_hex)
    assert any("番号が飛んでいる" in p for p in problems)
    assert any("つながっていない" in p for p in problems)


def test_deleting_the_last_entry_cannot_be_seen_from_inside(robot):
    """最後の行を消しても中身は矛盾しない。見抜くには外に控えた head（指紋）が要る。"""
    led = three(robot)
    fingerprint = led.head
    led.entries.pop()
    assert led.verify(trusted_public_key=robot.public_key_hex) == []
    assert led.head != fingerprint


def test_id_not_matching_public_key_is_detected(robot):
    led = three(robot)
    led.entries[0].robot_id = "robot:" + "0" * 16
    problems = led.verify()
    assert any("ID と公開鍵が合わない" in p for p in problems)


def test_malformed_public_key_reports_problem_instead_of_crashing(robot):
    led = three(robot)
    led.entries[1].public_key = "not-hex"
    problems = led.verify()
    assert any("seq 1" in p and "ID と公開鍵が合わない" in p for p in problems)


def test_malformed_hash_reports_problem_instead_of_crashing(robot):
    led = three(robot)
    led.entries[2].hash = "xyz"
    problems = led.verify()
    assert any("seq 2" in p for p in problems)


def test_wrong_trusted_key_flags_every_entry(robot):
    led = three(robot)
    other = RobotIdentity.generate()
    problems = led.verify(trusted_public_key=other.public_key_hex)
    assert sum("登録された鍵と違う" in p for p in problems) == 3


def test_append_does_not_share_the_data_dict(robot):
    led = Ledger()
    data = {"n": 1}
    e = led.append(robot, "x", data, t=0.0)
    data["n"] = 99
    assert e.data == {"n": 1}
    assert led.verify() == []


def test_append_with_none_data_and_default_time(robot):
    led = Ledger()
    e = led.append(robot, "x")
    assert e.data == {} and e.time > 0
    assert led.verify() == []


def test_entry_body_excludes_hash_and_signature(robot):
    e = three(robot).entries[0]
    assert "hash" not in e.body() and "signature" not in e.body()
    assert sha256_hex(canonical(e.body())) == e.hash


def test_load_missing_file_gives_empty_ledger(tmp_path):
    led = Ledger.load(tmp_path / "none.jsonl")
    assert led.entries == [] and led.head == GENESIS


def test_load_skips_blank_lines(robot, tmp_path):
    led = three(robot)
    p = tmp_path / "l.jsonl"
    led.save(p)
    p.write_text("\n" + p.read_text(encoding="utf-8").replace("\n", "\n\n"), encoding="utf-8")
    loaded = Ledger.load(p)
    assert len(loaded.entries) == 3
    assert loaded.verify(trusted_public_key=robot.public_key_hex) == []


def test_save_creates_missing_folders_and_one_line_per_entry(robot, tmp_path):
    p = tmp_path / "a" / "b" / "l.jsonl"
    three(robot).save(p)
    lines = p.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 3
    assert all(json.loads(x)["robot_id"] == robot.robot_id for x in lines)


def test_japanese_data_survives_save_and_load(robot, tmp_path):
    led = Ledger()
    led.append(robot, "判定", {"結果": "保留"}, t=0.0)
    p = tmp_path / "l.jsonl"
    led.save(p)
    assert "保留" in p.read_text(encoding="utf-8")  # \u 形式にしない
    assert Ledger.load(p).verify(trusted_public_key=robot.public_key_hex) == []


def test_load_or_create_writes_pub_file_and_reloads_same_id(tmp_path):
    p = tmp_path / "keys" / "robot.pem"
    a = RobotIdentity.load_or_create(p)
    assert p.with_suffix(".pub").read_text(encoding="utf-8").strip() == a.public_key_hex
    b = RobotIdentity.load_or_create(p)
    assert b.robot_id == a.robot_id
    assert verify_signature(a.public_key_hex, b"m", b.sign(b"m"))


def test_edit_after_load_is_detected(robot, tmp_path):
    p = tmp_path / "l.jsonl"
    three(robot).save(p)
    rows = [json.loads(x) for x in p.read_text(encoding="utf-8").splitlines()]
    rows[1]["data"]["point"] = 42
    p.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    problems = Ledger.load(p).verify(trusted_public_key=robot.public_key_hex)
    assert any("seq 1" in x and "書き換えられている" in x for x in problems)


def test_deepcopy_entries_are_independent(robot):
    led = three(robot)
    c = Ledger(copy.deepcopy(led.entries))
    c.entries[0].data["point"] = 7
    assert led.verify() == []
    assert c.verify() != []
    assert isinstance(c.entries[0], Entry)
