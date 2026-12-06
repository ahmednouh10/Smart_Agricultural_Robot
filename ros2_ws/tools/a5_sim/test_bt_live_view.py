"""Pure helpers of bt_live_view.py: the tree parser on a real bt_tree.xml shape, and the partial-line event reader."""
import io
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bt_live_view import parse_tree, read_new_events  # noqa: E402

XML = """<root BTCPP_format="4">
  <BehaviorTree ID="Brain" _fullpath="">
    <Fallback name="TopLevel" _uid="1">
      <SubTree ID="Mission" _fullpath="Mission::2" _uid="2"/>
      <SubTree ID="SafeStop" _fullpath="SafeStop::5" _uid="5"/>
    </Fallback>
  </BehaviorTree>
  <BehaviorTree ID="Mission" _fullpath="Mission::2">
    <Sequence name="Mission" _uid="3"><WaitForOperatorAck name="WaitForOperatorAck" _uid="4" purpose="start_row"/></Sequence>
  </BehaviorTree>
  <BehaviorTree ID="SafeStop" _fullpath="SafeStop::5">
    <HaltArmTrajectory name="HaltArmTrajectory" _uid="6"/>
  </BehaviorTree>
</root>"""


def test_subtrees_are_expanded_in_pre_order_with_parents():
    n = parse_tree(XML)
    assert [x["uid"] for x in n] == [1, 2, 3, 4, 5, 6]
    par = {x["uid"]: x["parent"] for x in n}
    assert par == {1: None, 2: 1, 3: 2, 4: 3, 5: 1, 6: 5}
    assert n[1]["id"] == "SubTree:Mission" and n[3]["attrs"] == {"purpose": "start_row"}


def test_reader_keeps_a_partial_line_for_later():
    buf = io.StringIO('{"uid":1,"status":"RUNNING"}\n{"uid":2,"sta')
    assert [e["uid"] for e in read_new_events(buf)] == [1]
    pos = buf.tell()
    buf.seek(0, 2)
    buf.write('tus":"SUCCESS"}\n')
    buf.seek(pos)
    assert read_new_events(buf) == [{"uid": 2, "status": "SUCCESS"}]


def test_real_dump_if_present():
    p = os.path.expanduser("~/.claude/jobs/1f25b3b8/tmp/bt_dump/bt_tree.xml")
    if not os.path.isfile(p):
        return
    n = parse_tree(open(p).read())
    uids = [x["uid"] for x in n]
    assert len(uids) == len(set(uids)) and uids == sorted(uids)   # BT.CPP uids are pre-order: the parser must reproduce that order
