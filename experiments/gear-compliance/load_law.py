"""Does the give beyond the encoders grow with the load on the hip roll? (#417: what plants B to E mean
on a body with half as much hip torque again.)

  python load_law.py            reads body.json next to it: the per-session medians of `body`

Three fits over the sessions, weighted as gear_compliance.spring_fit:
  spring     give = tau_hip / k_hip + tau_ankle / k_ankle      all of it grows with the load (plant E)
  constant   give = c               + tau_ankle / k_ankle      the hip's part does not (plants B, D)
  both       give = c + tau_hip / k_hip + tau_ankle / k_ankle  s = the share of the hip's part that
             grows with tau_hip (0 = constant, 1 = spring)
Bar, set before the fit: a law is identified on a side if its rms is the lower one in >= 95 % of 2000
session resamples and the other law's s (0 or 1) is outside s's 95 % interval."""
import json, os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
H_MIN = 0.7                                     # gear_compliance.H_MIN


def load_law(rows, nboot=2000, seed=0):
    rows = [r for r in rows if r["tau_hip"] > H_MIN]
    th, ta = (np.array([r[k] for r in rows]) for k in ("tau_hip", "tau_ankle"))
    y = np.array([r["sag_deg"] for r in rows])
    w = np.minimum([r["n"] for r in rows], 2000).astype(float)
    one = np.ones(len(y))
    X = dict(spring=np.c_[th, ta], constant=np.c_[one, ta], both=np.c_[one, th, ta])

    def fit(k, ii):
        s = np.sqrt(w[ii])
        b = np.linalg.lstsq(X[k][ii] * s[:, None], y[ii] * s, rcond=None)[0]
        return b, float(np.sqrt(np.average((y[ii] - X[k][ii] @ b) ** 2, weights=w[ii])))

    def share(b, ii):
        g = b[1] * np.average(th[ii], weights=w[ii])
        return g / (b[0] + g)
    al = np.arange(len(y))
    rng = np.random.default_rng(seed)
    lower, sh = [], []
    for _ in range(nboot):
        ii = rng.choice(al, len(al))
        lower.append(fit("spring", ii)[1] < fit("constant", ii)[1])
        sh.append(share(fit("both", ii)[0], ii))
    ci = [float(x) for x in np.percentile(sh, [2.5, 97.5])]
    p = float(np.mean(lower))
    return dict(sessions=len(y), tau_hip=[float(th.min()), float(np.median(th)), float(th.max())],
                rms={k: fit(k, al)[1] for k in X}, spring_better=p, share=float(share(fit("both", al)[0], al)),
                share_ci=ci, law=("spring" if p >= 0.95 and not ci[0] <= 0.0 <= ci[1] else
                                  "constant" if p <= 0.05 and not ci[0] <= 1.0 <= ci[1] else "not identified"))


if __name__ == "__main__":
    body = json.load(open(os.path.join(HERE, "body.json")))
    for s in "LR":
        f = load_law(body[s]["sessions"])
        print(f"{s} stance, {f['sessions']} sessions, tau_hip {f['tau_hip'][0]:.2f} to {f['tau_hip'][2]:.2f} "
              f"(median {f['tau_hip'][1]:.2f}) N m: rms " + ", ".join(f"{k} {v:.2f}" for k, v in f["rms"].items())
              + f" deg; spring better in {f['spring_better'] * 100:.0f} % of resamples; growing share "
              f"{f['share']:.1f} [{f['share_ci'][0]:.1f}, {f['share_ci'][1]:.1f}] -> {f['law']}")
