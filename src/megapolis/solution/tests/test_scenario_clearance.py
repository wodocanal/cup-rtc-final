import math
import pytest
from megapolis import field_grid
from megapolis.scenario_clearance import bus_path_clear


@pytest.mark.parametrize('angle', [0., .73, -2.1])
@pytest.mark.parametrize('vertical', [True, False])
def test_whole_segment_and_swept_body(angle, vertical):
    grid = dict(x=4.5, y=-1., yaw=angle)
    bus = dict(x=300, y=300, vertical=vertical)
    def check(*points):
        return bus_path_clear(grid, bus, [field_grid.world(grid, u, v) for u,v in points])
    assert not check((1.,2.), (3.,2.))  # endpoints alone would pass
    assert check((1.,2.35), (3.,2.35))
    assert check((1.,1.), (1.,1.)) and not check((2.,2.))
    assert check((1.,2.30), (3.,2.30)) is (not vertical)
    assert not check((math.nan, 2.))
