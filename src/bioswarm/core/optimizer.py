"""Pure-NumPy CMA-ES optimizer for tuning swarm controller parameters."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np


@dataclass
class CMAESConfig:
    mean_init: np.ndarray
    sigma0: float = 0.35
    bounds_low: np.ndarray | None = None
    bounds_high: np.ndarray | None = None
    popsize: int | None = None
    max_iters: int = 15
    seed: int = 42


@dataclass
class OptimizationResult:
    best_x: np.ndarray
    best_fitness: float
    history_best: list[float]
    history_mean: list[float]


class CMAESOptimizer:
    """(mu, lambda)-CMA-ES black-box optimizer using Hansen's standard update equations."""

    def __init__(self, cfg: CMAESConfig) -> None:
        self.mean = np.asarray(cfg.mean_init, dtype=np.float64).copy()
        self.dim = int(self.mean.size)
        if self.dim < 1:
            raise ValueError("Dimension must be >= 1")
        self.sigma = float(cfg.sigma0)
        self.low = (
            np.asarray(cfg.bounds_low, dtype=np.float64) if cfg.bounds_low is not None else None
        )
        self.high = (
            np.asarray(cfg.bounds_high, dtype=np.float64) if cfg.bounds_high is not None else None
        )
        self.max_iters = int(cfg.max_iters)
        self.rng = np.random.default_rng(cfg.seed)

        self.lam = (
            int(cfg.popsize)
            if cfg.popsize is not None
            else 4 + int(math.floor(3.0 * math.log(self.dim + 1)))
        )
        self.mu = max(1, self.lam // 2)

        raw_w = math.log(self.mu + 0.5) - np.log(np.arange(1, self.mu + 1, dtype=np.float64))
        self.weights = raw_w / np.sum(raw_w)
        self.mu_eff = 1.0 / float(np.sum(self.weights * self.weights))

        n = float(self.dim)
        self.c_sigma = (self.mu_eff + 2.0) / (n + self.mu_eff + 5.0)
        self.d_sigma = (
            1.0 + 2.0 * max(0.0, math.sqrt((self.mu_eff - 1.0) / (n + 1.0)) - 1.0) + self.c_sigma
        )
        self.c_c = (4.0 + self.mu_eff / n) / (n + 4.0 + 2.0 * self.mu_eff / n)
        self.c_1 = 2.0 / ((n + 1.3) ** 2 + self.mu_eff)
        self.c_mu = min(
            1.0 - self.c_1,
            2.0 * (self.mu_eff - 2.0 + 1.0 / self.mu_eff) / ((n + 2.0) ** 2 + self.mu_eff),
        )
        self.chi_n = math.sqrt(n) * (1.0 - 1.0 / (4.0 * n) + 1.0 / (21.0 * n * n))

        self.p_sigma = np.zeros(self.dim, dtype=np.float64)
        self.p_c = np.zeros(self.dim, dtype=np.float64)
        self.C = np.eye(self.dim, dtype=np.float64)
        self._B = np.eye(self.dim, dtype=np.float64)
        self._D = np.ones(self.dim, dtype=np.float64)
        self._inv_sqrt_C = np.eye(self.dim, dtype=np.float64)

    def _clip(self, x: np.ndarray) -> np.ndarray:
        out = x.copy()
        if self.low is not None:
            out = np.maximum(out, self.low)
        if self.high is not None:
            out = np.minimum(out, self.high)
        return out

    def ask(self) -> np.ndarray:
        z = self.rng.normal(0.0, 1.0, size=(self.lam, self.dim))
        steps = z @ (self._B * self._D[None, :]).T
        cands = self.mean[None, :] + self.sigma * steps
        for k in range(self.lam):
            cands[k] = self._clip(cands[k])
        return cands

    def tell(self, candidates: np.ndarray, fitnesses: np.ndarray) -> tuple[np.ndarray, float]:
        """Update distribution given candidate vectors and scalar minimization fitnesses."""
        order = np.argsort(fitnesses)
        best_x = candidates[order[0]].copy()
        best_f = float(fitnesses[order[0]])

        old_mean = self.mean.copy()
        selected = candidates[order[: self.mu]]
        self.mean = np.sum(self.weights[:, None] * selected, axis=0)
        self.mean = self._clip(self.mean)

        y_w = (self.mean - old_mean) / max(self.sigma, 1e-12)
        self.p_sigma = (1.0 - self.c_sigma) * self.p_sigma + math.sqrt(
            self.c_sigma * (2.0 - self.c_sigma) * self.mu_eff
        ) * (self._inv_sqrt_C @ y_w)

        norm_ps = float(np.linalg.norm(self.p_sigma))
        h_sig = float(
            norm_ps / math.sqrt(max(1.0 - (1.0 - self.c_sigma) ** 2, 1e-12))
            < (1.4 + 2.0 / (self.dim + 1.0)) * self.chi_n
        )
        self.p_c = (1.0 - self.c_c) * self.p_c + h_sig * math.sqrt(
            self.c_c * (2.0 - self.c_c) * self.mu_eff
        ) * y_w

        y_k = (selected - old_mean[None, :]) / max(self.sigma, 1e-12)
        rank_mu = np.zeros((self.dim, self.dim), dtype=np.float64)
        for i in range(self.mu):
            rank_mu += self.weights[i] * np.outer(y_k[i], y_k[i])

        delta_h = (1.0 - h_sig) * self.c_c * (2.0 - self.c_c)
        self.C = (
            (1.0 - self.c_1 - self.c_mu) * self.C
            + self.c_1 * (np.outer(self.p_c, self.p_c) + delta_h * self.C)
            + self.c_mu * rank_mu
        )
        self.C = 0.5 * (self.C + self.C.T)

        self.sigma *= math.exp((self.c_sigma / self.d_sigma) * (norm_ps / self.chi_n - 1.0))
        self.sigma = float(np.clip(self.sigma, 1e-6, 10.0))

        evals, evecs = np.linalg.eigh(self.C)
        evals = np.maximum(evals, 1e-12)
        self._D = np.sqrt(evals)
        self._B = evecs
        self._inv_sqrt_C = evecs @ np.diag(1.0 / self._D) @ evecs.T

        return best_x, best_f

    def optimize(self, objective_fn: Callable[[np.ndarray], float]) -> OptimizationResult:
        best_x = self.mean.copy()
        best_f = float("inf")
        hist_best: list[float] = []
        hist_mean: list[float] = []

        for _ in range(self.max_iters):
            cands = self.ask()
            fits = np.array([float(objective_fn(c)) for c in cands], dtype=np.float64)
            gen_best_x, gen_best_f = self.tell(cands, fits)
            if gen_best_f < best_f:
                best_f = gen_best_f
                best_x = gen_best_x.copy()
            hist_best.append(best_f)
            hist_mean.append(float(np.mean(fits)))

        return OptimizationResult(
            best_x=best_x,
            best_fitness=best_f,
            history_best=hist_best,
            history_mean=hist_mean,
        )
