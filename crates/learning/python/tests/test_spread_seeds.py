import unittest

from ripple_learning import SpreadEnv


class SpreadSeedTests(unittest.TestCase):
    def test_held_out_resets_do_not_reuse_training_mission_seeds(self) -> None:
        training = SpreadEnv()
        evaluation = SpreadEnv()
        trained_on = set()
        held_out = set()
        for seed in range(10_000, 10_020):
            _, infos = training.reset(seed=seed)
            trained_on.add(infos[training.agents[0]]["mission_seed"])
            _, infos = evaluation.reset(seed=seed, options={"held_out": True})
            held_out.add(infos[evaluation.agents[0]]["mission_seed"])

        self.assertEqual(len(held_out), 20)
        self.assertFalse(held_out & trained_on)
