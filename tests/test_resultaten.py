"""Telling van botsingen vóór en na de gedragsverandering."""
from make_results import after_switch, before_switch, paired_test, sign_test


def rij(behaviour, time, hit=1, seed=0):
    return dict(behaviour=behaviour, time=time, t_switch=8.0, collision_ped=hit, seed=seed, nominal_speed=1.0)


def test_voor_en_na_omslag():
    assert after_switch(rij("S3", 8.5)) and not before_switch(rij("S3", 8.5))
    assert before_switch(rij("S3", 7.0)) and before_switch(rij("S1", 9.0))
    assert not after_switch(rij("S3", 8.5, hit=0)) and not before_switch(rij("S3", 7.0, hit=0))


def test_zelfde_seed_telt_per_seed_een_keer():
    pairs = [(rij(b, 7.0, 0), rij(b, 7.0, 1)) for b in ("S1", "S2", "S3", "S4", "S5")]
    b, c, p_run, p_seed = paired_test(pairs, lambda r: r["collision_ped"] == 1)
    assert (b, c) == (0, 5) and p_run == sign_test(0, 5) and p_seed == 1.0
