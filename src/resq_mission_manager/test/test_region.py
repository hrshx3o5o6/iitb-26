import numpy as np

from resq_mission_manager.region import CoverageStats, CoverageView, RegionMask


def test_region_contains_by_world_position():
    cells = np.zeros((10, 10), dtype=bool)
    cells[2:5, 3:6] = True
    r = RegionMask(0.1, -1.0, 0.0, cells)
    assert r.contains(-0.65, 0.35) and not r.contains(0.5, 0.5) and not r.contains(-5.0, 0.0)


def test_coverage_stats_overall_and_in_region():
    g = np.full((10, 10), -1, dtype=np.int8)
    g[0:5, :] = 100          # seen
    g[5:7, :] = 0            # unseen patch
    g[7, :] = 50             # frontier
    g[8, :] = 2              # given up
    g[9, :] = 1              # sliver
    view = CoverageView(g, 0.5, 0.0, 0.0)
    st = view.stats()
    assert (st.seen_m2, st.unseen_m2, st.open_m2) == (12.5, 10.0, 10.0)
    assert abs(st.seen_fraction - 12.5 / 22.5) < 1e-9
    cells = np.zeros((5, 5), dtype=bool)
    cells[:, :2] = True      # world x in [0, 2): columns 0..3 of the 0.5 m grid
    region = RegionMask(1.0, 0.0, 0.0, cells)
    rs = view.stats(region)
    assert (rs.seen_m2, rs.unseen_m2, rs.open_m2) == (5.0, 4.0, 4.0)


def test_empty_stats_fraction_is_zero():
    assert CoverageStats(0.0, 0.0, 0.0).seen_fraction == 0.0
