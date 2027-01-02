"""The app's Go on a few pieces of ground that always come out the same. Everything is simulated"""
import pytest
pytest.importorskip('mujoco'); import ways


@pytest.mark.parametrize('kind,seed', [('over', 7002000), ('down', 7001002), ('steps', 7003000)])
def test_goes_over_slopes_and_steps(kind, seed): r = ways.go((kind, seed)); print(r); assert r['there'] and not r['fell']


@pytest.mark.parametrize('kind,seed', [('edge', 7007001), ('ditch', 7008002), ('ditch', 7008003), ('bank', 7009000)])
def test_stays_away_from_edges(kind, seed):
    """with the map from before, it walked over the first and into the two ditches"""
    r = ways.go((kind, seed)); print(r); assert not r['fell'] and r['close'] > ways.stuck.places.BODY and r['there'] == (kind == 'bank')
