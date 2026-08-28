"""Verify the P4 de-risking payload set (light/mid/heavy).

Each payload XML is composed onto the arm via ``build_ur5e_model`` (the same
attach path the identification pipeline uses) and its ground-truth inertial
parameters are read back with ``body_inertial_parameters_from_model``.
"""

from __future__ import annotations

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from ur5e_sim.core import names  # noqa: E402
from ur5e_sim.core.model_builder import build_ur5e_model  # noqa: E402
from ur5e_sim.identification import body_inertial_parameters_from_model  # noqa: E402

TARGET_MASS = {"light": 0.5, "mid": 1.5, "heavy": 3.0}
MASS_TOL = 0.05  # +/-5%


def _params(name: str):
    model, _ = build_ur5e_model(payload_xml=f"scenes/objects/payload_{name}.xml")
    return body_inertial_parameters_from_model(model, names.PAYLOAD_BODY)


@pytest.mark.parametrize("name", ["light", "mid", "heavy"])
def test_payload_mass_within_tolerance(name: str) -> None:
    params = _params(name)
    target = TARGET_MASS[name]
    assert params.mass == pytest.approx(target, rel=MASS_TOL)


def test_payload_com_offsets_are_distinct() -> None:
    coms = {name: _params(name).first_moments / _params(name).mass for name in TARGET_MASS}

    # Every pair of centres of mass must differ by a resolvable margin (1 cm).
    names = list(coms)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            offset = np.linalg.norm(coms[names[i]] - coms[names[j]])
            assert offset > 0.01, f"COM of {names[i]} and {names[j]} too close: {offset:.4f} m"


def test_payload_inertia_distributions_differ() -> None:
    # Sorted principal moments of inertia should differ across the three objects,
    # reflecting genuinely different mass distributions (identification difficulty).
    principals = {}
    for name in TARGET_MASS:
        params = _params(name)
        principals[name] = np.sort(np.linalg.eigvalsh(params.inertia_matrix))

    names = list(principals)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            assert not np.allclose(principals[names[i]], principals[names[j]], rtol=0.1), (
                f"Principal inertia of {names[i]} and {names[j]} too similar"
            )

    # The mid object is laterally asymmetric: it must carry a non-negligible
    # product of inertia, unlike the axially symmetric light/heavy objects.
    mid = _params("mid").inertia_matrix
    off_diagonal = np.abs(mid - np.diag(np.diag(mid))).max()
    assert off_diagonal > 1e-3, "mid payload should have a non-zero product of inertia"
