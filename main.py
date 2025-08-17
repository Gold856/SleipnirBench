from typing import Callable

from jormungandr.autodiff import Variable
from jormungandr.autodiff import log
from jormungandr.optimization import Problem

ks = 0.20996
kg = 0.49136
kv = 0.57408
ka = 0.020402
Vmax = 12
a = 93.333

A = -kv / ka
B = 1 / ka
U1 = Vmax - ks - kg
U2 = -Vmax + ks - kg


current_state = (0, 0)
goal_state = (10, 0)


def trapezoid_profile(v: Variable, state: tuple[float, float], a: float):
    return state[0] + (v**2 - state[1] ** 2) / (2 * a)


def exponential_profile(
    v: Variable, state: tuple[float, float], A: float, B: float, U: float
):
    return (
        state[0]
        - (state[1] / A)
        + (v / A)
        - (((B * U) / A**2) * log((A * v + B * U) / (A * state[1] + B * U)))
    )


def inflection_point(
    name: str,
    accelerate: Callable[[Variable], Variable],
    brake: Callable[[Variable], Variable],
    guess: float,
):
    problem = Problem()
    v = problem.decision_variable()
    difference = brake(v) - accelerate(v)
    problem.minimize(difference * difference)
    v.set_value(guess)

    problem.solve(diagnostics=False, tolerance=1e-3)

    print(f"{name}: v: {v.value()}; x err: {(brake(v) - accelerate(v)).value()}")
    return v.value()


inflection_point(
    "trapezoid-trapezoid",
    lambda v: trapezoid_profile(v, current_state, a),
    lambda v: trapezoid_profile(v, goal_state, -a),
    0.5,
)
inflection_point(
    "exponential-exponential",
    lambda v: exponential_profile(v, current_state, A, B, U1),
    lambda v: exponential_profile(v, goal_state, A, B, U2),
    0.5,
)
inflection_point(
    "trapezoid-exponential",
    lambda v: trapezoid_profile(v, current_state, a),
    lambda v: exponential_profile(v, goal_state, A, B, U2),
    0.5,
)
inflection_point(
    "exponential-trapezoid",
    lambda v: exponential_profile(v, current_state, A, B, U1),
    lambda v: trapezoid_profile(v, goal_state, -a),
    0.5,
)
