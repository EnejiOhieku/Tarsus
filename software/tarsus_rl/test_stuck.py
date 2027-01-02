"""stuck.py on a few pieces of ground that always come out the same. Everything is simulated"""
import pytest
pytest.importorskip('mujoco'); import stuck


@pytest.mark.parametrize('level,seed', [(.6, 930000), (.9, 930004)])
def test_pipes_hold_it_until_it_lifts_its_feet_higher(level, seed):
    a = stuck.trial(('usual', 'pipes', level, seed, False)); assert a['way'] < .6 and a['stuck'] and not a['rescues']
    b = stuck.trial(('usual', 'pipes', level, seed, True)); assert b['way'] >= 1 and not b['fell'] and b['rescues'] and all(x['freed'] for x in b['rescues']) and b['notes'][0][0] == 'Was stuck, got free'


@pytest.mark.parametrize('who', ['usual', 'network'])
def test_no_false_alarm_on_flat_ground(who): r = stuck.trial((who, 'flat', .6, 930001, True)); assert r['way'] >= 1 and not r['rescues'] and not r['stuck'] and not r['fell']
