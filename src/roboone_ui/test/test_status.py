# -*- coding: utf-8 -*-
"""ui_status の状態 → 表示の対応 (status()) を確かめる。ROS は起こさない。"""

from roboone_ui.status_node import BEEP_ON_ENTER, LED_OF, status


def test_motion_not_up():
    assert status(None, False, None)[0] == 'nomotion'
    # 自律が true でも motion が居なければ自律表示にしない
    assert status(None, True, 'CHASE x')[0] == 'nomotion'


def test_relax_wins_over_autonomy():
    assert status('RELAX', True, 'CHASE x')[:2] == ('relax', 'RELAX')
    assert status('RELAX walk=static', False, None)[0] == 'relax'


def test_manual_line2():
    assert status('HOLD', False, None)[:3] == ('manual', 'HOLD', '')
    assert status('WALK walk=static', False, None)[:3] == ('manual', 'WALK', 'static')
    assert status('WALK walk=static march', False, None)[2] == 'march'
    assert status('MOTION:punch_r', False, None)[1:3] == ('MOTION', 'punch_r')


def test_autonomy_shows_behavior():
    assert status('WALK', True, 'CHASE opponent 0.8m')[:3] == ('auto', 'AUTO WALK', 'CHASE')
    # behavior が上がっていない = 自律に入ったのに動かない
    assert status('HOLD', True, None)[2] == 'no behavior'


def test_lines_fit_oled():
    for m in ('RELAX', 'ARMING', 'HOLD', 'WALK walk=static march', 'STAY', 'MOTION:turn_l'):
        for auto in (False, True):
            _, l1, l2, _ = status(m, auto, None)
            assert len(l1) <= 12 and len(l2) <= 12, (m, auto, l1, l2)


def test_presets_exist_in_ui_node():
    from roboone_ui.ui_node import BUZZER_PATTERNS, LED_PATTERNS
    assert set(LED_OF.values()) <= set(LED_PATTERNS)
    assert set(BEEP_ON_ENTER.values()) <= set(BUZZER_PATTERNS)
