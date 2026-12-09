  def test_parser_updated_list(self):
    msgs = [("CAN_FD_MESSAGE", 10), ]
    parser = CANParser(TEST_DBC, msgs, 0)
    packer = CANPacker(TEST_DBC)
    state = parser.message_states[245]
    assert state.update_count == 0

    msg = packer.make_can_msg("CAN_FD_MESSAGE", 0, {})
    ret = parser.update([1, [msg]])
    assert ret == {245}
    assert state.update_count == 1

    ret = parser.update([])
    assert len(ret) == 0
    assert state.update_count == 1

    msg = packer.make_can_msg("CAN_FD_MESSAGE", 0, {})
    ret = parser.update([2, [msg]])
    assert ret == {245}
    assert state.update_count == 2
