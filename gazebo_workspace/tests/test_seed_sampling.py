"""Unit tests for deterministic seed-driven episode parameter sampling."""

from episode_sampler import load_experiment_config, sample_episode_variation


def test_nominal_without_randomization_is_exact():
    cfg = load_experiment_config()
    s1 = sample_episode_variation(cfg, "corridor", seed=1, randomize=False)
    s2 = sample_episode_variation(cfg, "corridor", seed=999, randomize=False)
    assert s1["robot_start"] == (-9.0, 0.0, 0.0)
    assert s1["humans"]["agent1"]["start"] == (9.0, 0.0, 3.1415)
    assert s1["humans"]["agent1"]["desired_velocity"] == 0.45
    assert s1["humans"] == s2["humans"]


def test_randomized_seeds_are_reproducible_and_distinct():
    cfg = load_experiment_config()
    a1 = sample_episode_variation(cfg, "corridor", seed=101, randomize=True)
    a2 = sample_episode_variation(cfg, "corridor", seed=101, randomize=True)
    b1 = sample_episode_variation(cfg, "corridor", seed=102, randomize=True)

    assert a1 == a2
    assert a1["humans"]["agent1"]["desired_velocity"] != b1["humans"]["agent1"]["desired_velocity"]
    assert a1["humans"]["agent1"]["start"] != b1["humans"]["agent1"]["start"]
    assert -1.1 <= a1["humans"]["agent1"]["start"][1] <= 1.1
