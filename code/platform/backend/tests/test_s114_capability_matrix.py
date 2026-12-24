"""票114：行业中心能力矩阵数据契约（被验证对象 × 品类，状态与 110 同源）。"""
from app.services.industry import load_pack

EXPECTED_OBJECTS = ["航线", "场景", "故障响应", "检出模型", "策略"]
VALID_STATUS = {"已覆盖", "roadmap"}


def test_capability_matrix_contract():
    pack = load_pack("power_inspection")
    matrix = pack["capability_matrix"]
    rows = matrix["rows"]
    assert [r["object"] for r in rows] == EXPECTED_OBJECTS
    assert matrix["note"]
    for row in rows:
        for cat in ("dog", "drone"):
            assert row[cat]["status"] in VALID_STATUS
            assert row[cat].get("note")


def test_capability_matrix_has_both_categories_on_every_row():
    rows = load_pack("power_inspection")["capability_matrix"]["rows"]
    for row in rows:
        assert set(row) == {"object", "dog", "drone"}
