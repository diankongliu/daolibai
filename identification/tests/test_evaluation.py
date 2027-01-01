"""指标、多步端点评估、模型比较与输入分布统计测试。"""

from __future__ import annotations

import numpy as np
import pytest

from identification.constants import (
    MODEL_FULL,
    MODEL_NO_PWM,
    MODEL_PERSISTENCE,
    STATE_ORDER,
)
from identification.dataset import RolloutWindows
from identification.evaluation import (
    compare_models,
    evaluate_rollout_horizons,
    input_distribution,
    per_step_rmse,
    regression_metrics,
)


def _make_windows() -> RolloutWindows:
    initial = np.array([[0.0, 0.0, 0.0, 0.0], [10.0, 0.0, 0.0, 0.0]])
    controls = np.zeros((2, 3))
    targets = np.zeros((2, 3, 4))
    targets[0, :, 0] = [1.0, 2.0, 3.0]
    targets[1, :, 0] = [10.0, 20.0, 30.0]
    start_ts = np.array([100, 200], dtype=np.int64)
    target_ts = np.array(
        [[105, 110, 115], [205, 210, 215]], dtype=np.int64
    )
    return RolloutWindows(
        initial_states=initial,
        controls=controls,
        target_states=targets,
        start_timestamps_ms=start_ts,
        target_timestamps_ms=target_ts,
        start_frame_seq=np.array([1, 2], dtype=np.int64),
        start_raw_indices=np.array([0, 1], dtype=np.int64),
        sources=("test", "test"),
    )


def test_regression_metrics_rmse_mae_r2_and_zero_variance() -> None:
    y_true = np.array([[1.0, 2.0, 3.0, 4.0], [3.0, 4.0, 5.0, 4.0]])
    y_pred = np.array([[1.0, 2.0, 3.0, 5.0], [4.0, 5.0, 6.0, 4.0]])
    metrics = regression_metrics(y_true, y_pred)

    for state in ("theta", "theta_dot", "alpha"):
        assert metrics[state]["rmse"] == pytest.approx(np.sqrt(0.5))
        assert metrics[state]["mae"] == pytest.approx(0.5)
        assert metrics[state]["r2"] == pytest.approx(0.5)
    assert metrics["alpha_dot"]["rmse"] == pytest.approx(np.sqrt(0.5))
    assert metrics["alpha_dot"]["mae"] == pytest.approx(0.5)
    assert metrics["alpha_dot"]["r2"] is None


def test_evaluate_rollout_horizons_uses_the_same_windows_and_endpoints() -> None:
    windows = _make_windows()
    predictions = windows.target_states.copy()
    for step in range(3):
        predictions[:, step, 0] += float(step + 1)
    result = evaluate_rollout_horizons(
        windows, {"offset_model": predictions}, horizons=[3, 1, 2]
    )
    assert result["n_windows"] == 2
    assert result["window_steps"] == 3
    assert result["horizon_steps"] == [1, 2, 3]
    assert result["horizon_seconds"] == [0.005, 0.01, 0.015]
    assert result["by_horizon"]["1"]["seconds"] == pytest.approx(0.005)
    for step in (1, 2, 3):
        entry = result["by_horizon"][str(step)]
        assert entry["n_samples"] == 2
        metrics = entry["models"]["offset_model"]
        assert metrics["theta"]["rmse"] == pytest.approx(float(step))
        for state in ("theta_dot", "alpha", "alpha_dot"):
            assert metrics[state]["rmse"] == pytest.approx(0.0)


def test_evaluate_rollout_horizons_rejects_wrong_shape() -> None:
    windows = _make_windows()
    with pytest.raises(ValueError, match="形状"):
        evaluate_rollout_horizons(
            windows, {"bad": np.zeros((2, 2, 4))}, horizons=[1]
        )
    with pytest.raises(ValueError, match="至少需要一个"):
        evaluate_rollout_horizons(windows, {}, horizons=[1])
    with pytest.raises(ValueError, match="超出窗口长度"):
        evaluate_rollout_horizons(
            windows, {"m": windows.target_states.copy()}, horizons=[4]
        )


def test_per_step_rmse_matches_endpoint_metrics() -> None:
    windows = _make_windows()
    predictions = windows.target_states.copy()
    for step in range(3):
        predictions[:, step, 0] += float(step + 1)
    curve = per_step_rmse(windows.target_states, predictions)
    assert curve.shape == (3, 4)
    np.testing.assert_allclose(curve[:, 0], [1.0, 2.0, 3.0])
    np.testing.assert_allclose(curve[:, 1:], 0.0)
    result = evaluate_rollout_horizons(
        windows, {"offset_model": predictions}, horizons=[1, 2, 3]
    )
    for step in (1, 2, 3):
        assert result["by_horizon"][str(step)]["models"]["offset_model"]["theta"][
            "rmse"
        ] == pytest.approx(curve[step - 1, 0])


def test_compare_models_reports_pwm_and_baseline_contributions() -> None:
    def metrics(rmse_values: dict[str, float]) -> dict[str, dict[str, float]]:
        return {
            state: {
                "rmse": rmse_values[state],
                "mae": 1.0,
                "r2": 0.5,
            }
            for state in STATE_ORDER
        }

    by_model = {
        MODEL_PERSISTENCE: metrics(
            {"theta": 4.0, "theta_dot": 2.0, "alpha": 1.0, "alpha_dot": 5.0}
        ),
        MODEL_NO_PWM: metrics(
            {"theta": 3.0, "theta_dot": 2.0, "alpha": 1.0, "alpha_dot": 5.0}
        ),
        MODEL_FULL: metrics(
            {"theta": 2.0, "theta_dot": 1.0, "alpha": 1.5, "alpha_dot": 4.0}
        ),
    }
    comparison = compare_models(by_model)
    pwm = comparison["rmse_reduction_with_pwm_vs_no_pwm_pct"]
    no_pwm = comparison["rmse_reduction_no_pwm_vs_persistence_pct"]
    best = comparison["best_model_by_rmse"]

    assert pwm["theta"] == pytest.approx(100.0 * (3.0 - 2.0) / 3.0)
    assert pwm["theta_dot"] == pytest.approx(50.0)
    assert pwm["alpha"] == pytest.approx(-50.0)
    assert pwm["alpha_dot"] == pytest.approx(20.0)
    assert no_pwm["theta"] == pytest.approx(25.0)
    assert no_pwm["theta_dot"] == pytest.approx(0.0)
    assert best["theta"] == MODEL_FULL
    assert best["theta_dot"] == MODEL_FULL
    assert best["alpha"] == MODEL_PERSISTENCE  # 并列时按持久性→无PWM→完整顺序取先者
    assert best["alpha_dot"] == MODEL_FULL


def test_input_distribution_histogram_and_threshold_counts() -> None:
    pwm = np.array([-50, 0, 20, 50], dtype=np.int64)
    controls = pwm / 100.0
    summary = input_distribution(controls, pwm)
    assert summary["n_rows"] == 4
    assert summary["u"]["mean"] == pytest.approx(0.05)
    assert summary["u"]["min"] == pytest.approx(-0.5)
    assert summary["u"]["max"] == pytest.approx(0.5)
    raw = summary["pwm_applied"]
    assert raw["min"] == -50
    assert raw["max"] == 50
    assert raw["zero_count"] == 1
    assert raw["abs_ge_20_count"] == 3
    assert raw["abs_ge_50_count"] == 2
    assert raw["saturation_abs_100_count"] == 0
    assert sum(item["count"] for item in raw["histogram"]) == 4
    assert {item["pwm_applied"]: item["count"] for item in raw["histogram"]} == {
        -50: 1,
        0: 1,
        20: 1,
        50: 1,
    }
