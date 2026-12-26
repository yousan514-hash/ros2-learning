"""ShotMatcher の端の場合（古いものの切り捨て・同じ時刻の画像・組にならない結果）。"""
from robot_ledger.ledger import sha256_hex
from robot_ledger.shot_matcher import ShotMatcher


def test_each_result_is_emitted_only_once():
    m = ShotMatcher()
    m.add_shot({"seq": 1, "stamp": [1, 0]})
    m.add_image((1, 0), b"a")
    assert len(m.add_result({"seq": 1})) == 1
    # 同じ画像・shot がもう一度届いても、出した結果は二重に出ない
    assert m.add_image((1, 0), b"a") == []
    assert m.add_shot({"seq": 1, "stamp": [1, 0]}) == []


def test_result_without_shot_stays_waiting_and_does_not_block_others():
    m = ShotMatcher()
    m.add_image((5, 0), b"x")
    assert m.add_result({"seq": 9}) == []  # shot のない結果は待ったまま
    m.add_shot({"seq": 2, "stamp": [5, 0]})
    ready = m.add_result({"seq": 2})
    assert ready == [({"seq": 2}, sha256_hex(b"x"))]
    assert 9 in m.waiting


def test_old_entries_are_trimmed_to_keep():
    m = ShotMatcher(keep=3)
    for i in range(1, 6):
        m.add_shot({"seq": i, "stamp": [i, 0]})
    assert list(m.stamp_of_seq) == [3, 4, 5]
    for i in range(1, 6):
        m.add_image((i, 0), bytes([i]))
    assert len(m.sha_of_stamp) == 3
    # 切り捨てられた seq 1 の結果は、画像があっても組にならない
    assert m.add_result({"seq": 1}) == []
    assert m.add_result({"seq": 5}) == [({"seq": 5}, sha256_hex(bytes([5])))]


def test_stamp_accepts_list_or_tuple_and_bytes_like():
    m = ShotMatcher()
    m.add_shot({"seq": 1, "stamp": (7, 8)})
    m.add_image([7, 8], bytearray(b"img"))
    assert m.add_result({"seq": 1}) == [({"seq": 1}, sha256_hex(b"img"))]
