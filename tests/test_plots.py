"""Small synthetic fixtures for paired summaries, never written to result files."""
import unittest
from unittest.mock import patch

import numpy as np

import plots


def row(series, seed, success=1, travel="10"):
    return dict(series=series, seed=seed, scenario="S1", speed_nominal_m_s="0.3",
                success=success, collision=1-success, timeout=0, plan_mean_ms="4",
                travel_s=travel if success else "", min_clearance_m="0.1" if success else "-0.01")


class MatchedPlots(unittest.TestCase):
    def test_duplicates_rejected(self):
        same = row("grid", 0)
        with self.assertRaises(ValueError):
            plots.matched_groups([same, same], lambda r: r["series"], ("seed",))

    @patch("plots.save")
    def test_rates_keep_failures_travel_uses_joint_successes(self, save):
        rows = [row("grid", 0), row("grid", 1, success=0), row("mppi", 1, travel="95"),
                row("mppi", 0, travel="11"), row("mppi", 2, success=0)]
        with self.assertWarnsRegex(UserWarning, "2 matched cases"):
            plots.comparison(rows, "grid", None, "Planner", "test", None)
        fig = save.call_args.args[0]
        self.addCleanup(plots.plt.close, fig)
        outcomes, clearance, travel, _ = fig.axes
        np.testing.assert_allclose([p.get_height() for p in outcomes.patches], [50, 100, 50, 0, 0, 0])
        np.testing.assert_allclose(clearance.lines[0].get_ydata(), [0.045, 0.1])
        np.testing.assert_allclose(travel.lines[0].get_ydata(), [10, 11])

    @patch("plots.save")
    def test_no_joint_success_or_pedestrian(self, save):
        rows = [dict(row(s, 0, success=0), scenario="S0", min_clearance_m="", speed_nominal_m_s="")
                for s in ("grid", "mppi")]
        plots.experiments(rows, None)
        fig = save.call_args.args[0]
        self.addCleanup(plots.plt.close, fig)
        for ax in fig.axes[1:3]:
            self.assertFalse(ax.lines)
            self.assertEqual(ax.texts[0].get_text(), "No eligible trials")
