"""最小二乘参数恢复、标准化还原、模型维度与滚动预测测试。"""

from __future__ import annotations

import numpy as np
import pytest

from identification.constants import STATE_ORDER
from identification.modeling import (
    eigen_analysis,
    fit_linear_model,
    rollout_persistence,
)
from identification.tests.helpers import make_linear_system


def test_least_squares_recovers_known_parameters_from_synthetic_states() -> None:
    A_known, B_known, c_known, states, controls = make_linear_system(700)
    model = fit_linear_model(states[:-1], states[1:], controls)

    assert model.rank == 6
    assert model.rank == len(model.feature_columns)
    assert model.condition_number is not None and model.condition_number < 100.0
    np.testing.assert_allclose(model.A, A_known, rtol=1e-10, atol=1e-10)
    np.testing.assert_allclose(model.B, B_known, rtol=1e-10, atol=1e-10)
    np.testing.assert_allclose(model.c, c_known, rtol=1e-10, atol=1e-10)
    np.testing.assert_allclose(
        model.predict_one_step(states[:-1], controls),
        states[1:],
        rtol=1e-10,
        atol=1e-10,
    )


def test_standardization_uses_only_fit_statistics_and_restores_units() -> None:
    _, _, _, states, controls = make_linear_system(500)
    features = np.column_stack([states[:-1], controls])
    model = fit_linear_model(states[:-1], states[1:], controls)

    # 标准化均值/缩放严格来自拟合输入（状态+u），目标未被标准化。
    np.testing.assert_allclose(model.scaler_mean, features.mean(axis=0))
    np.testing.assert_allclose(model.scaler_scale, features.std(axis=0, ddof=0))
    assert model.feature_columns == (*STATE_ORDER, "u", "intercept")
    # 最终参数已回到原始单位，可直接用未标准化输入作精确一步/多步预测。
    np.testing.assert_allclose(
        model.predict_one_step(states[:-1], controls),
        states[1:],
        atol=1e-11,
        rtol=1e-11,
    )


def test_no_pwm_model_recovers_reduced_system_and_ignores_pwm() -> None:
    rng = np.random.default_rng(7)
    n = 800
    states = rng.normal(size=(n, 4))
    A_known = np.array(
        [
            [0.95, 0.02, 0.00, 0.01],
            [-0.03, 0.90, 0.04, 0.00],
            [0.01, 0.00, 0.97, -0.02],
            [0.00, 0.02, -0.01, 0.92],
        ]
    )
    c_known = np.array([[0.01], [-0.02], [0.03], [0.04]])
    next_states = states @ A_known.T + c_known.T

    model = fit_linear_model(states, next_states)
    assert model.include_input is False
    assert model.B is None
    assert model.feature_columns == (*STATE_ORDER, "intercept")
    assert model.A.shape == (4, 4)
    assert model.c.shape == (4, 1)
    np.testing.assert_allclose(model.A, A_known, rtol=1e-11, atol=1e-11)
    np.testing.assert_allclose(model.c, c_known, rtol=1e-11, atol=1e-11)
    np.testing.assert_allclose(model.predict_one_step(states), next_states, atol=1e-11)

    # 无 PWM 模型不应因传入不同 controls 而改变预测或滚动轨迹。
    initial = states[:4]
    zero_controls = np.zeros((4, 8))
    arbitrary_controls = rng.uniform(-1.0, 1.0, size=(4, 8))
    np.testing.assert_allclose(
        model.predict_one_step(initial, zero_controls[:, 0]),
        model.predict_one_step(initial, arbitrary_controls[:, 0]),
    )
    np.testing.assert_allclose(
        model.rollout(initial, zero_controls),
        model.rollout(initial, arbitrary_controls),
    )


def test_model_output_dimensions_and_rollout_recurrence() -> None:
    _, _, _, states, controls = make_linear_system(400)
    model = fit_linear_model(states[:-1], states[1:], controls)
    assert model.A.shape == (4, 4)
    assert model.B is not None and model.B.shape == (4, 1)
    assert model.c.shape == (4, 1)

    initial = states[:3]
    one_step = model.predict_one_step(initial, controls[:3])
    assert one_step.shape == (3, 4)

    horizon = 6
    window_controls = controls[: 3 * horizon].reshape(3, horizon)
    trajectory = model.rollout(initial, window_controls)
    assert trajectory.shape == (3, horizon, 4)

    # 手动递推：第 1 步之后只使用模型自己的预测，绝不使用真实后续状态。
    expected = np.empty_like(trajectory)
    predicted = initial.copy()
    for step in range(horizon):
        predicted = (
            predicted @ model.A.T
            + window_controls[:, step][:, None] * model.B.T
            + model.c.T
        )
        expected[:, step, :] = predicted
    np.testing.assert_allclose(trajectory, expected, atol=1e-12, rtol=1e-12)

    # 若错误地把真实第 1 步状态重新注入，则第 2 步会不同。
    reinjected_step1 = (
        states[1:4] @ model.A.T
        + window_controls[:, 1][:, None] * model.B.T
        + model.c.T
    )
    assert not np.allclose(trajectory[:, 1, :], reinjected_step1)


def test_rollout_persistence_repeats_initial_state() -> None:
    initial = np.arange(12, dtype=np.float64).reshape(3, 4)
    result = rollout_persistence(initial, 5)
    assert result.shape == (3, 5, 4)
    for step in range(5):
        np.testing.assert_array_equal(result[:, step, :], initial)


def test_eigen_analysis_reports_without_modifying_matrix() -> None:
    A = np.diag([0.5, -0.5, 1.2, 1.0])
    before = A.copy()
    result = eigen_analysis(A)
    np.testing.assert_array_equal(A, before)
    assert result["matrix_modified_for_stability"] is False
    assert result["spectral_radius"] == pytest.approx(1.2)
    magnitudes = sorted(item["magnitude"] for item in result["eigenvalues"])
    np.testing.assert_allclose(magnitudes, [0.5, 0.5, 1.0, 1.2])


def test_rank_deficient_design_is_reported_not_hidden() -> None:
    n = 50
    states = np.tile(np.array([1.0, 2.0, 3.0, 4.0]), (n, 1))
    controls = np.zeros(n)
    next_states = np.tile(np.array([1.1, 2.1, 3.1, 4.1]), (n, 1))
    model = fit_linear_model(states, next_states, controls)
    assert model.rank < len(model.feature_columns)
    assert model.condition_number is None
    assert model.raw_physical_rank < len(model.feature_columns)
    assert model.raw_physical_condition_number is None
