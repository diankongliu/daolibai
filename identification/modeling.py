"""离散线性状态空间最小二乘辨识。

模型形式（固定）::

    s[k+1] = Ad @ s[k] + Bd @ u[k] + c
    s = [theta, theta_dot, alpha, alpha_dot]
    u = pwm_applied / 100.0

拟合仅使用 ``numpy.linalg.lstsq`` 普通最小二乘。若启用特征标准化，仅用
拟合集的状态/输入统计量，目标不标准化，最终参数严格还原为原始物理单位。
本模块不修改参数、不施加稳定性约束、不使用验证集或测试集进行拟合。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from .constants import CONTROL_UNIT, SAMPLE_PERIOD_S, STATE_ORDER


def _as_float_array(value: np.ndarray | list[float], name: str, shape: tuple[int, ...]) -> np.ndarray:
    array = np.asarray(value, dtype=np.float64)
    if array.shape != shape:
        raise ValueError(f"{name} 形状应为 {shape}，实际为 {array.shape}")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} 含 NaN/Inf")
    return array


@dataclass(frozen=True)
class LinearModel:
    """带可选控制输入的离散仿射线性模型（最终参数为原始物理单位）。"""

    A: np.ndarray
    B: np.ndarray | None
    c: np.ndarray
    include_input: bool
    feature_columns: tuple[str, ...]
    scaler_mean: np.ndarray
    scaler_scale: np.ndarray
    rank: int
    singular_values: np.ndarray
    condition_number: float | None
    raw_physical_singular_values: np.ndarray
    raw_physical_condition_number: float | None
    raw_physical_rank: int
    n_samples: int
    residual_sum_of_squares: float

    def __post_init__(self) -> None:
        if self.A.shape != (4, 4):
            raise ValueError(f"A 形状必须为 (4, 4)，实际 {self.A.shape}")
        if self.c.shape != (4, 1):
            raise ValueError(f"c 形状必须为 (4, 1)，实际 {self.c.shape}")
        if self.B is not None and self.B.shape != (4, 1):
            raise ValueError(f"B 形状必须为 (4, 1)，实际 {self.B.shape}")
        if self.include_input and self.B is None:
            raise ValueError("include_input=True 时 B 不能为空")
        if not self.include_input and self.B is not None:
            raise ValueError("无输入模型的 B 应为 None")

    def predict_one_step(
        self,
        states: np.ndarray,
        controls: np.ndarray | None = None,
    ) -> np.ndarray:
        """单步预测 ``(n, 4)``；目标不是重新注入，而是直接输出一步。"""

        state_array = np.asarray(states, dtype=np.float64)
        if state_array.ndim != 2 or state_array.shape[1] != 4:
            raise ValueError(f"states 形状应为 (n, 4)，实际 {state_array.shape}")
        if self.include_input:
            if controls is None:
                raise ValueError("含 PWM 模型必须提供 controls")
            control_array = np.asarray(controls, dtype=np.float64).reshape(-1)
            if control_array.shape[0] != state_array.shape[0]:
                raise ValueError("controls 长度必须与 states 行数一致")
            prediction = (
                state_array @ self.A.T
                + control_array[:, None] * self.B.T
                + self.c.T
            )
        else:
            # 无 PWM 基准不接受输入影响；controls 参数仅为统一调用接口。
            prediction = state_array @ self.A.T + self.c.T
        return prediction

    def rollout(
        self,
        initial_states: np.ndarray,
        controls: np.ndarray,
    ) -> np.ndarray:
        """离线开环滚动预测。

        ``initial_states``: ``(W, 4)``；``controls``: ``(W, H)``，为记录中
        窗口内的输入。返回 ``(W, H, 4)``，第 ``k`` 个输出对应第 ``k+1`` 步。
        循环中只使用模型自身上一时刻的预测和记录输入，不读取真实后续状态。
        """

        initial_array = np.asarray(initial_states, dtype=np.float64)
        if initial_array.ndim != 2 or initial_array.shape[1] != 4:
            raise ValueError(
                f"initial_states 形状应为 (W, 4)，实际 {initial_array.shape}"
            )
        initial = _as_float_array(
            initial_array, "initial_states", (initial_array.shape[0], 4)
        )
        control_array = np.asarray(controls, dtype=np.float64)
        if control_array.ndim != 2 or control_array.shape[0] != initial.shape[0]:
            raise ValueError(
                f"controls 形状应为 ({initial.shape[0]}, H)，实际 {control_array.shape}"
            )
        if control_array.shape[1] < 1:
            raise ValueError("controls 至少需要 1 步")
        if not np.all(np.isfinite(control_array)):
            raise ValueError("controls 含 NaN/Inf")
        horizon = control_array.shape[1]
        predicted = initial.copy()
        trajectory = np.empty((initial.shape[0], horizon, 4), dtype=np.float64)
        for step in range(horizon):
            if self.include_input:
                predicted = (
                    predicted @ self.A.T
                    + control_array[:, step : step + 1] * self.B.T
                    + self.c.T
                )
            else:
                predicted = predicted @ self.A.T + self.c.T
            trajectory[:, step, :] = predicted
        return trajectory


def fit_linear_model(
    states: np.ndarray,
    next_states: np.ndarray,
    controls: np.ndarray | None = None,
) -> LinearModel:
    """用 ``numpy.linalg.lstsq`` 在给定拟合集上估计模型。

    参数
    ----
    states, next_states:
        ``(n, 4)``；目标为下一时刻真实状态。
    controls:
        ``(n,)`` 时拟合含 PWM 的完整模型；``None`` 时拟合无 PWM 线性基准。

    特征标准化仅使用本次传入状态/输入的均值与总体标准差（ddof=0），截距与
    目标不标准化。``Ad/Bd/c`` 已还原为原始物理单位；馈入验证/测试特征时
    无需再次标准化。
    """

    state_array = np.asarray(states, dtype=np.float64)
    target_array = np.asarray(next_states, dtype=np.float64)
    if state_array.ndim != 2 or state_array.shape[1] != 4:
        raise ValueError(f"states 形状应为 (n, 4)，实际 {state_array.shape}")
    if target_array.shape != state_array.shape:
        raise ValueError(
            f"next_states 形状应与 states 相同 {state_array.shape}，实际 {target_array.shape}"
        )
    if state_array.shape[0] < 7:
        raise ValueError("拟合至少需要 7 个单步样本")
    if not np.all(np.isfinite(state_array)) or not np.all(np.isfinite(target_array)):
        raise ValueError("拟合数据含 NaN/Inf")

    include_input = controls is not None
    if include_input:
        control_array = np.asarray(controls, dtype=np.float64).reshape(-1)
        if control_array.shape[0] != state_array.shape[0]:
            raise ValueError("controls 长度必须与 states 行数一致")
        if not np.all(np.isfinite(control_array)):
            raise ValueError("controls 含 NaN/Inf")
        feature_matrix = np.column_stack([state_array, control_array])
        feature_columns = tuple(STATE_ORDER) + ("u", "intercept")
    else:
        feature_matrix = state_array.copy()
        feature_columns = tuple(STATE_ORDER) + ("intercept",)

    n_samples, n_features = feature_matrix.shape
    n_columns = n_features + 1  # 未标准化的截距列
    if n_samples < n_columns:
        raise ValueError(
            f"拟合样本数 {n_samples} 小于设计矩阵列数 {n_columns}，参数不可辨识"
        )

    feature_mean = feature_matrix.mean(axis=0)
    feature_std = feature_matrix.std(axis=0, ddof=0)
    # 常量特征用 1 作为缩放，标准化列为 0；设计矩阵秩诊断会如实反映不可辨识性。
    safe_scale = np.where(feature_std > 0.0, feature_std, 1.0)
    standardized = (feature_matrix - feature_mean) / safe_scale
    design_matrix = np.column_stack([standardized, np.ones(n_samples, dtype=np.float64)])

    coefficients, _, rank, singular_values = np.linalg.lstsq(
        design_matrix, target_array, rcond=None
    )

    # 还原到原始物理单位：
    # z_j = (x_j - mu_j) / sd_j
    # y = sum_j A_std[:, j] z_j + b0
    #   = (A_std / sd) x + (b0 - (A_std / sd) mu)
    A = coefficients[:4, :].T / safe_scale[:4]
    if include_input:
        B = (coefficients[4, :] / safe_scale[4]).reshape(4, 1)
        c = (
            coefficients[n_columns - 1, :]
            - A @ feature_mean[:4]
            - B[:, 0] * feature_mean[4]
        ).reshape(4, 1)
    else:
        B = None
        c = (
            coefficients[n_columns - 1, :] - A @ feature_mean[:4]
        ).reshape(4, 1)

    singular_values = np.asarray(singular_values, dtype=np.float64)
    if rank == n_columns and singular_values[-1] > 0.0:
        condition_number: float | None = float(
            singular_values[0] / singular_values[-1]
        )
    else:
        condition_number = None

    # 原始物理单位设计矩阵只作诊断报告，不用于求解。
    raw_design = np.column_stack(
        [feature_matrix, np.ones(n_samples, dtype=np.float64)]
    )
    raw_singular_values = np.linalg.svd(raw_design, compute_uv=False)
    raw_rank = int(np.linalg.matrix_rank(raw_design))
    if raw_rank == n_columns and raw_singular_values[-1] > 0.0:
        raw_condition: float | None = float(
            raw_singular_values[0] / raw_singular_values[-1]
        )
    else:
        raw_condition = None

    residual = target_array - design_matrix @ coefficients
    residual_sum_of_squares = float(np.sum(residual**2))

    return LinearModel(
        A=A,
        B=B,
        c=c,
        include_input=include_input,
        feature_columns=feature_columns,
        scaler_mean=feature_mean,
        scaler_scale=safe_scale,
        rank=int(rank),
        singular_values=singular_values,
        condition_number=condition_number,
        raw_physical_singular_values=raw_singular_values,
        raw_physical_condition_number=raw_condition,
        raw_physical_rank=raw_rank,
        n_samples=n_samples,
        residual_sum_of_squares=residual_sum_of_squares,
    )


def rollout_persistence(
    initial_states: np.ndarray,
    horizon_steps: int,
) -> np.ndarray:
    """持久性基准的滚动预测：未来每一步都保持窗口初始状态。"""

    initial = np.asarray(initial_states, dtype=np.float64)
    if initial.ndim != 2 or initial.shape[1] != 4:
        raise ValueError(f"initial_states 形状应为 (W, 4)，实际 {initial.shape}")
    if isinstance(horizon_steps, bool) or not isinstance(horizon_steps, int):
        raise TypeError("horizon_steps 必须为整数")
    if horizon_steps < 1:
        raise ValueError("horizon_steps 必须 >= 1")
    return np.repeat(initial[:, None, :], horizon_steps, axis=1)


def eigen_analysis(A: np.ndarray) -> dict[str, Any]:
    """计算 Ad 的特征值与谱半径；仅诊断，不修改矩阵。"""

    matrix = np.asarray(A, dtype=np.float64)
    if matrix.shape != (4, 4):
        raise ValueError(f"A 形状必须为 (4, 4)，实际 {matrix.shape}")
    values = np.linalg.eigvals(matrix)
    ordered = sorted(
        values, key=lambda value: (-abs(value), -value.real, -value.imag)
    )
    eigenvalues = [
        {
            "real": float(value.real),
            "imag": float(value.imag),
            "magnitude": float(abs(value)),
        }
        for value in ordered
    ]
    return {
        "eigenvalues": eigenvalues,
        "spectral_radius": float(max(abs(value) for value in ordered)),
        "matrix_modified_for_stability": False,
        "note": (
            "特征值只描述拟合得到的离散线性 A 矩阵；系统由固定 PID 闭环数据辨识，"
            "倒立摆开环本身可能不稳定。不能仅凭特征值是否大于 1 判定辨识失败或"
            "系统稳定，也不能把该谱半径当作物理解释或闭环稳定性证明。"
        ),
    }


def model_diagnostics(model: LinearModel) -> dict[str, Any]:
    """返回用于 model.json 的拟合诊断（标准化及原始物理设计矩阵）。"""

    standardized_columns = list(STATE_ORDER)
    if model.include_input:
        standardized_columns.append("u")
    return {
        "method": "ordinary_least_squares_numpy_linalg_lstsq",
        "regularization": None,
        "target": "s[k+1] in physical units",
        "target_standardized": False,
        "design_matrix_columns": list(model.feature_columns),
        "n_samples": model.n_samples,
        "n_columns": len(model.feature_columns),
        "rank": model.rank,
        "full_column_rank": model.rank == len(model.feature_columns),
        "singular_values": [float(value) for value in model.singular_values],
        "condition_number": model.condition_number,
        "standardization": {
            "applied": True,
            "fitted_on": "fit split transitions only",
            "standardized_columns": standardized_columns,
            "intercept_standardized": False,
            "target_standardized": False,
            "fit_mean": [float(value) for value in model.scaler_mean],
            "fit_scale_ddof0": [float(value) for value in model.scaler_scale],
            "fit_std_fallback_note": (
                "零方差特征以 1 作为缩放并在标准化后成为常量列；"
                "其不可辨识性会反映在秩与条件数中。"
            ),
            "restored_to_physical_units": True,
        },
        "raw_physical_design_matrix": {
            "columns": list(model.feature_columns),
            "rank": model.raw_physical_rank,
            "full_column_rank": model.raw_physical_rank == len(model.feature_columns),
            "singular_values": [
                float(value) for value in model.raw_physical_singular_values
            ],
            "condition_number": model.raw_physical_condition_number,
        },
        "residual_sum_of_squares": model.residual_sum_of_squares,
    }


def physical_model_metadata() -> dict[str, Any]:
    """模型方程与物理单位说明的公共片段。"""

    return {
        "equation": "s[k+1] = Ad @ s[k] + Bd @ u[k] + c",
        "state_order": list(STATE_ORDER),
        "sample_period_s": SAMPLE_PERIOD_S,
        "control_unit": CONTROL_UNIT,
        "control_definition": "u[k] = pwm_applied[k] / 100.0",
    }
