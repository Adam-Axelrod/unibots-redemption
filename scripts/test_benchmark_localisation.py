# scripts/test_benchmark_localisation.py
# Run with: python3 -m pytest scripts/test_benchmark_localisation.py

import math

import pytest

from benchmark_localisation import command_at, pair, summarise


def _row(t, valid, pos=0.001, yaw=0.1, reason='ok', **extra):
    return {'t': t, 'valid': valid, 'pos_err_m': pos, 'yaw_err_deg': yaw,
            'reason': reason, **extra}


# Truth is held between physics steps: an estimate takes the latest truth at or before it
def test_pair_holds_latest_truth():
    truths = [(0.00, 0, 0, 0), (0.01, 1, 0, 0), (0.02, 2, 0, 0)]
    pairs, unmatched = pair([(0.01, 9, 9, 9), (0.019, 9, 9, 9), (0.5, 9, 9, 9),
                             (-1.0, 9, 9, 9)], truths, 0.025)

    assert [p[1][1] for p in pairs] == [1, 1]
    assert unmatched == 2


def test_summary_counts():
    rows = [_row(0.0, False, reason='insufficient'),
            _row(0.1, True),
            _row(0.2, True, pos=0.05),
            _row(0.3, True, pos=0.2),
            _row(0.4, True, yaw=6.0),
            _row(0.5, False, pos=0.01),
            _row(0.6, False, pos=0.01, reason='no scan points or walls'),
            _row(0.7, True)]
    m = summarise(rows)

    assert (m['scans'], m['valid']) == (8, 5)
    assert (m['in_spec'], m['out_of_spec'], m['false_valid']) == (2, 1, 2)
    assert m['false_invalid'] == 2
    assert m['first_valid_s'] == 0.1 and m['init_success']
    assert m['longest_gap_s'] == pytest.approx(0.2)
    assert m['pos_max'] == 0.2


# Offline, a rejection only counts as false when the scan was observable
def test_false_invalid_needs_observability():
    rows = [_row(0.0, True, observable=True), _row(0.1, False, observable=False),
            _row(0.2, False, observable=True)]
    m = summarise(rows)

    assert m['false_invalid'] == 1
    assert m['observable_coverage'] == 0.5
    assert m['valid_unobservable'] == 0


def test_initialisation_failures():
    late = summarise([_row(0.0, False, reason='x'), _row(2.5, True)])
    wrong = summarise([_row(0.0, True, pos=0.2), _row(0.1, True)])

    assert not late['init_success'] and not wrong['init_success']
    assert wrong['first_accurate_s'] == 0.1


def test_recovery_after_outage():
    rows = [_row(t / 10, not 2 <= t < 5) for t in range(10)]
    m = summarise(rows, outage=(0.2, 0.5))

    assert m['valid_in_outage'] == 0
    assert m['recovery_s'] == pytest.approx(0.0)
    assert m['longest_gap_s'] == pytest.approx(0.3)


def test_trailing_gap_and_no_valid():
    assert summarise([_row(0.0, True), _row(0.1, False)])['longest_gap_s'] == pytest.approx(0.1)
    assert math.isnan(summarise([_row(0.0, False, reason='x')])['longest_gap_s'])


def test_command_schedule():
    motion = [(1.0, 0.1, 0.0, 0.0), (2.0, 0.0, 0.2, 0.0)]

    assert command_at(motion, 0.5) == (0.1, 0.0, 0.0)
    assert command_at(motion, 1.0) == (0.0, 0.2, 0.0)
    assert command_at(motion, 3.5) == (0.0, 0.0, 0.0)


def test_rejection_reasons_ranked():
    from benchmark_localisation import _reasons
    rows = [_row(0, False, reason='lost'), _row(1, False, reason='lost'),
            _row(2, False, reason='range check failed'), _row(3, True)]

    assert _reasons(rows) == 'lost 2; range check failed 1'


# Onsets are the first gross scan of each episode within a trial
def test_attribution_counts_onsets():
    from benchmark_localisation import attribution_table

    def r(t, valid, pos, feasible=True):
        return {**_row(t, valid, pos=pos), 'config': 'E0', 'scenario': 'x', 'start': 'n',
                'motion': 'm', 'seed': 1, 'check_feasibility': feasible, 'check_range': True,
                'check_observability': True, 'check_continuity': True}
    rows = [r(0, True, 0.2, feasible=False), r(1, True, 0.3), r(2, True, 0.01),
            r(3, True, 0.2, feasible=False)]
    lines = attribution_table(rows).splitlines()

    assert '| x | E0 gross scans | 3 | 2 | 0 | 0 | 0 | 2 |' in lines
    assert '| x | E0 gross onsets | 2 | 2 | 0 | 0 | 0 | 2 |' in lines
