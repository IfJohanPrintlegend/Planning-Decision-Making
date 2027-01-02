"""
mppi.py -- DE PLANNER
=====================
Informatietheoretische MPPI (Williams 2019; vgl. 5-14 van het rapport), in NumPy.

Per regelstap:
 1. sample K ruisreeksen eps ~ N(0, Sigma) rond de nominale inputs U (N x 2)
 2. rol v = U + eps uit met het bicycle model (dat begrenst a, delta en v zelf)
 3. bereken de kosten S_k (costs.py) plus de correctie  gamma * som_t u_t' Sigma^-1 eps_{k,t}
 4. gewichten w_k = exp(-(S_k - min S) / lambda), genormaliseerd
 5. U <- U + som_k w_k eps_k; voer U[0] uit en schuif U één stap op (warm start)
De correctie in stap 3 is de verhouding p(V)/q(V|U) uit vgl. 12, op een constante na die voor
alle rollouts gelijk is en dus in het normaliseren wegvalt. gamma = lambda (1 - ALPHA), met ALPHA = 0.
"""
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np
from costs import TrajectoryCost
from dynamics import rollout


def importance_weights(costs, lam):
    """w_k ~ exp(-S_k / lambda). Eerst het minimum eraf: anders wordt exp() overal 0 of inf."""
    w = np.exp(-(costs - costs.min()) / lam)
    return w / w.sum()


class MPPI:
    name = "mppi"

    def __init__(self, obstacles, seed=0, K=C.K, N=C.N, lam=C.LAMBDA, d_safe=C.D_SAFE,
                 sigma=(C.SIGMA_A, C.SIGMA_DELTA), alpha=C.ALPHA):
        self.K, self.N, self.lam, self.sigma = K, N, lam, np.array(sigma)
        self.gamma = lam * (1 - alpha)  # gewicht van de correctie; alpha = 0 geeft lambda (rapport)
        self.cost = TrajectoryCost(obstacles, d_safe)
        self.rng = np.random.default_rng(seed)
        self.U = np.zeros((N, 2))
        self.s = 0.0                    # voortgang langs het pad
        self.last = {}                  # gegevens voor plots

    def plan(self, observation, path):
        """observation: (toestand (4,), voorspellingen (P, N, 2) of None). Geeft de input (a, delta) voor deze stap."""
        state, predictions = observation
        self.s = float(path.project(state[:2], self.s, ahead=0.5)[0])

        eps = self.rng.normal(size=(self.K, self.N, 2)) * self.sigma                # 1
        X = rollout(state, self.U + eps)                                            # 2
        S = self.cost(X, path, self.s, predictions)                              # 3
        S = S + self.gamma * (self.U / self.sigma ** 2 * eps).sum((1, 2))
        w = importance_weights(S, self.lam)                                         # 4
        self.U = self.U + np.tensordot(w, eps, axes=1)                              # 5
        self.U = np.clip(self.U, [C.A_MIN, -C.DELTA_MAX], [C.A_MAX, C.DELTA_MAX])

        self.last = dict(samples=X, weights=w, ess=1 / (w ** 2).sum(), plan=rollout(state, self.U[None])[0])
        u = self.U[0].copy()
        self.U = np.vstack([self.U[1:], self.U[-1:]])
        return u
