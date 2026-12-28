"""peaq の記録の形に書き出すテスト。公式の資料に書かれた確かめ方・欄の決まりに沿って確かめる。"""
import hashlib
import os

import pytest

from robot_ledger import peaq_format as P
from robot_ledger.inspection_ledger import inspection_record, thresholds_version
from robot_ledger.ledger import Ledger, RobotIdentity, sha256_hex, verify_signature


@pytest.fixture
def robot():
    return RobotIdentity.generate()


def test_keccak256_known_values_and_same_permutation_as_sha3():
    assert P.keccak256(b"").hex() == "c5d2460186f7233c927e7db2dcc703c0e500b653ca82273b7bfad8045d85a470"
    assert P.keccak256(b"abc").hex() == "4e03657aea45a94fc7d47ba826c8d667c0d1e6e33a64a036ec44f58fa12d6c45"
    # 詰め物の1バイトだけ変えた SHA3-256 が hashlib と一致する = 置換が正しい（長さはブロックの境目を含む）
    for n in (0, 1, 135, 136, 137, 271, 272, 1000):
        m = os.urandom(n)
        assert P.sha3_256_pure(m) == hashlib.sha3_256(m).digest()
    assert P.keccak256(b"abc") != hashlib.sha3_256(b"abc").digest()


def test_cid_v1_raw_matches_known_empty_block():
    assert P.cid_v1_raw(b"") == "bafkreihdwdcefgh4dqkjv67uzcmw7ojee6xedzdetojuzjevtenxquvyku"


def test_envelope_follows_official_verification_steps(robot):
    data = b'{"verdict":"OK"}'
    env = P.make_envelope(data, robot, "2026-11-07T00:00:00.000Z")
    assert env["schema"] == "peaq-ipfs-envelope@v1"
    assert env["payload"]["dataSha256"] == hashlib.sha256(data).hexdigest()
    # ed25519 は challenge "<dataSha256>|<createdAt>|<robotId>"（UTF-8）のバイト列そのものに署名する
    msg = f"{env['payload']['dataSha256']}|2026-11-07T00:00:00.000Z|{robot.robot_id}".encode("utf-8")
    assert verify_signature(env["proof"]["publicKeyHex"], msg, env["proof"]["signatureHex"])
    assert P.verify_envelope(env, data, trusted_public_key=robot.public_key_hex) == []


def test_envelope_detects_tampering(robot):
    data = b'{"verdict":"HOLD"}'
    env = P.make_envelope(data, robot, "2026-11-07T00:00:00.000Z")
    assert any("SHA-256" in p for p in P.verify_envelope(env, b'{"verdict":"OK"}'))
    moved = {**env, "header": {**env["header"], "createdAt": "2026-11-08T00:00:00.000Z"}}
    assert any("署名" in p for p in P.verify_envelope(moved, data))
    other = RobotIdentity.generate()
    assert any("登録された鍵" in p for p in P.verify_envelope(env, data, trusted_public_key=other.public_key_hex))
    sr = {**env, "proof": {**env["proof"], "algorithm": "sr25519"}}
    assert any("sr25519" in p for p in P.verify_envelope(sr, data))


def test_event_rules_from_official_docs():
    good = P.make_event(P.EVENT_ACTIVITY, 1, 1770000000, b"{}", b"{}")
    problems, data_hash = P.validate_event(good, now=1770000001)
    assert problems == [] and data_hash == "0x" + P.keccak256(b"{}").hex()
    rev = P.make_event(P.EVENT_REVENUE, 1200, 1770000000, None, b"{}", currency="JPY")
    assert P.validate_event(rev) == ([], None)
    bad = {
        "event_type": {**good, "event_type": 2},
        "value": {**good, "value": -1},
        "currency_activity": {**good, "currency": "JPY"},
        "currency_revenue": {**rev, "currency": "yen"},
        "raw_0x": {**good, "raw_data_hex": "0x"},
        "trust_1_without_tx": {**good, "trust_level": 1},
        "chain": {**good, "source_chain_id": 1},
        "metadata_size": {**good, "metadata_hex": "0x" + "00" * 4097},
        "future": good,
    }
    for name, ev in bad.items():
        problems, _ = P.validate_event(ev, now=1769999999 if name == "future" else None)
        assert problems, name


def test_ledger_entry_to_envelope_and_event(robot):
    led = Ledger()
    th = thresholds_version({"t_ok": 1})
    e = led.append(robot, "inspection",
                   inspection_record("nut_M6", "top", "OK", 2.5, "clean", th, sha256_hex(b"png")), t=1770000000.25)
    env = P.entry_envelope(e, robot)
    assert env["header"]["createdAt"] == "2026-02-02T02:40:00.250Z"
    assert P.verify_envelope(env, P.entry_bytes(e), robot.public_key_hex) == []
    ev = P.inspection_event(e, counted=True)
    problems, data_hash = P.validate_event(ev)
    assert problems == [] and ev["timestamp"] == 1770000000
    assert data_hash == "0x" + P.keccak256(P.entry_bytes(e)).hex()
    e.data["verdict"] = "NG"  # 封筒を作ったあとで台帳の行を書き換える → 照らし合わせで見抜ける
    assert P.verify_envelope(env, P.entry_bytes(e), robot.public_key_hex)


# ---- 端の場合（封筒・イベント・請求のイベント）----
def _env(robot, data=b"row"):
    return P.make_envelope(data, robot, "2026-02-02T02:40:00.250Z")


def test_envelope_missing_fields_and_wrong_schema(robot):
    env = _env(robot)
    assert P.verify_envelope({}, b"row") == ["封筒の欄が足りない"]
    assert P.verify_envelope(None, b"row") == ["封筒の欄が足りない"]
    cut = {**env, "proof": {k: v for k, v in env["proof"].items() if k != "signatureHex"}}
    assert P.verify_envelope(cut, b"row") == ["封筒の欄が足りない"]
    assert any("形式" in p for p in P.verify_envelope({**env, "schema": "x@0"}, b"row"))


def test_envelope_untrusted_key_and_unknown_algorithm(robot):
    env = _env(robot)
    other = RobotIdentity.generate()
    # 署名そのものは正しいが、登録された鍵ではない
    assert P.verify_envelope(env, b"row") == []
    assert any("登録された鍵" in p for p in P.verify_envelope(env, b"row", other.public_key_hex))
    sr = {**env, "proof": {**env["proof"], "algorithm": "sr25519"}}
    assert any("sr25519" in p for p in P.verify_envelope(sr, b"row"))
    odd = {**env, "proof": {**env["proof"], "algorithm": "rsa"}}
    assert any("知らない署名の方式" in p for p in P.verify_envelope(odd, b"row"))


def test_envelope_header_change_breaks_signature_and_cid_is_optional(robot):
    env = _env(robot)
    moved = {**env, "header": {**env["header"], "robotId": "someone-else"}}
    assert any("署名" in p for p in P.verify_envelope(moved, b"row"))
    late = {**env, "header": {**env["header"], "createdAt": "2026-02-03T00:00:00.000Z"}}
    assert any("署名" in p for p in P.verify_envelope(late, b"row"))
    # CID なしの封筒でも、SHA-256 と署名で確かめられる。CID が入っていて合わなければ見抜く
    nocid = P.make_envelope(b"row", robot, "2026-02-02T02:40:00.250Z", with_cid=False)
    assert nocid["payload"]["dataCid"] == "" and P.verify_envelope(nocid, b"row") == []
    wrong = {**env, "payload": {**env["payload"], "dataCid": P.cid_v1_raw(b"other")}}
    assert any("CID" in p for p in P.verify_envelope(wrong, b"row"))


def test_validate_event_boundaries():
    ok = P.make_event(P.EVENT_ACTIVITY, 0, 1, None)  # value 0・timestamp 1・raw なしは通る
    assert P.validate_event(ok, now=1) == ([], None)  # now と同じ時刻は未来ではない
    assert P.validate_event({**ok, "timestamp": 2}, now=1)[0]
    assert P.validate_event({**ok, "timestamp": 0})[0]
    assert P.validate_event({**ok, "value": True})[0]  # bool は整数として扱わない
    assert P.validate_event({**ok, "machine_id": -1})[0]
    assert P.validate_event({**ok, "trust_level": 3})[0]
    on_chain = {**ok, "trust_level": P.TRUST_ON_CHAIN, "source_tx_hash": "0xabc"}
    assert P.validate_event(on_chain)[0] == []
    full = {**ok, "metadata_hex": "0x" + "00" * P.METADATA_MAX_BYTES}
    assert P.validate_event(full)[0] == []
    assert P.validate_event({**full, "metadata_hex": "0x" + "00" * (P.METADATA_MAX_BYTES + 1)})[0]
    assert P.validate_event({**ok, "raw_data_hex": "0xzz"})[0]
    for cur in ("JP", "JPY", "A" * 10, "A" * 11, "jpy"):
        rev = P.make_event(P.EVENT_REVENUE, 1, 1, None, currency=cur)
        assert bool(P.validate_event(rev)[0]) == (cur in ("JP", "A" * 11, "jpy")), cur


def test_bill_event_is_revenue_in_jpy_and_clamps_negative_amount():
    summary = {"amount": 1200, "counted": 12}
    ev = P.bill_event(summary, "scopefp", "cellhead", "factoryhead", 1770000000.9)
    problems, data_hash = P.validate_event(ev)
    assert problems == [] and ev["event_type"] == P.EVENT_REVENUE
    assert ev["value"] == 1200 and ev["currency"] == "JPY" and ev["timestamp"] == 1770000000
    assert data_hash is not None
    # 同じ入力なら同じ dataHash、請求の内訳が1つ違えば別の dataHash
    again = P.bill_event(summary, "scopefp", "cellhead", "factoryhead", 1770000005)
    assert P.validate_event(again)[1] == data_hash
    other = P.bill_event({**summary, "counted": 11}, "scopefp", "cellhead", "factoryhead", 1770000000)
    assert P.validate_event(other)[1] != data_hash
    assert P.bill_event({"amount": -5}, "s", "c", "f", 1770000000)["value"] == 0
