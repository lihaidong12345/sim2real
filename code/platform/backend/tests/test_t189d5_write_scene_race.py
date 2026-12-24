"""票 189 刀 5 实勘缺陷修复 · write_scene 稳态跳写（8 worker 并发 spawn 竞态根治）。

d5 首跑实锤：write_text 先截断后写非原子，两个 kannonzaki worker 并发构造场景
env 时一方读到空文件 = ParseXML empty file（d1~d4 四跑侥幸未触发）。修复 = 内容
同则跳过写（确定性生成逐位同 = 零行为变化，稳态零写零竞态窗口）。

覆盖：同内容二写不触碰文件（mtime 纳秒/字节数不变 = 无截断窗口）、内容变化
重写生效。沿 test_t129_p0_pipeline 同式（get_robot b2 真副本目录）。
"""
import sys
from pathlib import Path

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
if str(M4P) not in sys.path:
    sys.path.insert(0, str(M4P))

from robots import get_robot, write_scene  # noqa: E402


def test_write_scene_skip_on_identical():
    robot = get_robot("b2")
    extra = '    <geom name="m4p_t189d5_floor" type="plane" size="0 0 0.05" group="1"/>\n'
    p1 = write_scene(robot, "m4p_t189d5_skip", extra, floor=False)
    st1 = p1.stat()
    # 同内容二写：路径不变且文件未被触碰（mtime/size 不变 = 无截断竞态窗口）
    p2 = write_scene(robot, "m4p_t189d5_skip", extra, floor=False)
    st2 = p2.stat()
    assert p1 == p2
    assert (st1.st_mtime_ns, st1.st_size) == (st2.st_mtime_ns, st2.st_size)


def test_write_scene_rewrites_on_change():
    robot = get_robot("b2")
    extra = '    <geom name="m4p_t189d5_floor" type="plane" size="0 0 0.05" group="1"/>\n'
    p1 = write_scene(robot, "m4p_t189d5_skip2", extra, floor=False)
    before = p1.read_text(encoding="utf-8")
    p2 = write_scene(robot, "m4p_t189d5_skip2",
                     extra + '    <geom name="m4p_t189d5_wall" type="box" size="1 1 1" pos="9 9 9"/>\n',
                     floor=False)
    after = p2.read_text(encoding="utf-8")
    assert p1 == p2
    assert after != before and "m4p_t189d5_wall" in after
