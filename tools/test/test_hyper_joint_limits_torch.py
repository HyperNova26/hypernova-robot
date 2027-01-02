# SPDX-License-Identifier: Apache-2.0
"""From the repository root, run python -B -m unittest tools.test.test_hyper_joint_limits_torch."""
import importlib.util
import itertools
import json
import unittest

from tools.check_hyper_joint_limits import KINDS, LEGS, project, violations

HAS_TORCH = importlib.util.find_spec("torch") is not None
if HAS_TORCH:
    import torch

    from policies.hyper.joint_limits_torch import DEFAULT_PROFILE, HyperJointLimits


# HYPER policy order differs from the leg-major JSON order.
NAMES = tuple(f"{leg}_{kind}_joint" for kind in KINDS for leg in LEGS)


@unittest.skipUnless(HAS_TORCH, "optional PyTorch dependency")
class TestHyperJointLimits(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(DEFAULT_PROFILE.read_text(encoding="utf-8"))
        self.limits = HyperJointLimits(NAMES, dtype=torch.float64)
        self.nominal = torch.tensor([self.config["joints"][n]["nominal_rad"] for n in NAMES],
                                    dtype=torch.float64)

    def test_batched_projection_and_soft_violations(self):
        self.check_batch(self.config, self.limits)

    def test_explicit_simulation_profile(self):
        path = DEFAULT_PROFILE.with_name("joint_limits_v0.2_sim.json")
        limits = HyperJointLimits(NAMES, profile_path=path, dtype=torch.float64)
        self.check_batch(json.loads(path.read_text(encoding="utf-8")), limits)

    def check_batch(self, config, limits):
        # Include poses well inside the soft bounds as well as extreme targets.
        generator = torch.Generator().manual_seed(20261110)
        scale = torch.linspace(0, 0.8, 4096, dtype=torch.float64).unsqueeze(-1)
        q = self.nominal + torch.randn(4096, 12, generator=generator, dtype=torch.float64) * scale
        result = limits.project(q)
        joint, front = limits.soft_loss(q)
        reference, bad = [], []
        for row in q.tolist():
            pose = dict(zip(NAMES, row))
            out = project(config, pose)
            reference.append([out[name] for name in NAMES])
            self.assertFalse(violations(config, out, "command"))
            bad.append(bool(violations(config, pose, "soft")))
        torch.testing.assert_close(result, q.new_tensor(reference), atol=1e-14, rtol=0)
        self.assertEqual((joint + front > 1e-10).tolist(), bad)
        torch.testing.assert_close(limits.project(result), result)

    def test_all_4096_corners_in_reversed_order(self):
        names = tuple(reversed(self.config["joints"]))
        limits = HyperJointLimits(names, dtype=torch.float64)
        axes = [self.config["joints"][n]["command_rad"] for n in names]
        corners = list(itertools.product(*axes))
        reference = []
        for row in corners:
            out = project(self.config, dict(zip(names, row)))
            reference.append([out[name] for name in names])
        q = torch.tensor(corners, dtype=torch.float64)
        torch.testing.assert_close(limits.project(q), q.new_tensor(reference), atol=1e-14, rtol=0)

    def test_raw_action_preserved_and_clipped_hip_drives_thigh(self):
        limits = HyperJointLimits(NAMES)
        raw = torch.zeros(2, 3, 12)
        raw[..., :2] = torch.tensor([12.0, -12.0])
        raw[..., 4:6] = 3
        before = raw.clone()
        target = limits.target_from_action(raw)
        torch.testing.assert_close(raw, before)
        torch.testing.assert_close(target, limits.project(self.nominal.float() + 0.25 * before))
        torch.testing.assert_close(target[..., 4:6], torch.full((2, 3, 2), 0.905))

    def test_mirror_swaps_legs_and_reverses_only_hips(self):
        def mirror(q):
            swap = q[..., [1, 0, 3, 2, 5, 4, 7, 6, 9, 8, 11, 10]]
            return swap * q.new_tensor([-1] * 4 + [1] * 8)

        q = self.nominal + torch.linspace(-0.7, 0.7, 60, dtype=torch.float64).reshape(12, 5).T
        torch.testing.assert_close(self.limits.project(mirror(q)), mirror(self.limits.project(q)))
        torch.testing.assert_close(self.limits.soft_loss(mirror(q)), self.limits.soft_loss(q))

    def test_soft_boundary_and_outward_sign(self):
        q = self.nominal.repeat(3, 1)
        q[:, :2] = q.new_tensor([0.2, -0.2])
        q[:, 4:6] = 1.38 - 1.65 * 0.2
        q[1, 4:6] += 1e-5
        q[2, :2] = q.new_tensor([-0.1, 0.1])
        q[2, 4:6] = 1.15
        q[2, 8:10] = q.new_tensor([-2.0, -1.0])
        joint, front = self.limits.soft_loss(q)
        torch.testing.assert_close(joint, q.new_zeros(3))
        torch.testing.assert_close(front, q.new_tensor([0, 2e-5, 0]), atol=1e-14, rtol=0)

    def test_loss_and_gradients_use_unclipped_actual_position(self):
        q = self.nominal.clone()
        q[:2] = q.new_tensor([0.4, -0.4])
        q[4:6] = 1.1
        q[8] = -2.3
        before = q.clone()
        q.requires_grad_()
        joint, front = self.limits.soft_loss(q)
        self.assertAlmostEqual(joint.item(), 2 * 0.15 + 0.3)
        self.assertAlmostEqual(front.item(), 2 * (1.1 + 1.65 * 0.4 - 1.38))
        (joint + front).backward()
        torch.testing.assert_close(q.grad, q.new_tensor([2.65, -2.65, 0, 0, 1, 1, 0, 0, -1, 0, 0, 0]))
        torch.testing.assert_close(q, before)
        self.assertTrue(torch.autograd.gradcheck(self.limits.soft_loss, (q,)))

    def test_reject_bad_layout_names_and_nonfinite_input(self):
        for names in (NAMES[:-1], NAMES[:-1] + (NAMES[0],), NAMES[:-1] + ("unknown",)):
            with self.assertRaises(ValueError):
                HyperJointLimits(names)
        for method in (self.limits.project, self.limits.target_from_action, self.limits.soft_loss):
            with self.assertRaises(ValueError):
                method(self.nominal[:1])
            with self.assertRaises(TypeError):
                method(self.nominal.long())
            for value in (float("inf"), -float("inf"), float("nan")):
                with self.assertRaises(ValueError):
                    method(torch.full_like(self.nominal, value))
