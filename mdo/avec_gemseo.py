"""Formulations MDF et IDF dans GEMSEO."""

import numpy as np
from gemseo import configure_logger, create_scenario
from gemseo.core.discipline import Discipline as GemseoDiscipline
from gemseo.formulation import IDF_Settings, MDF_Settings
from gemseo.mda import MDAChain_Settings, MDAGaussSeidel_Settings
from gemseo.optimization import SLSQP_Settings
from gemseo.space import DesignSpace

from .avec_openmdao import TARGETS
from .modele import BOUNDS, START, disciplines, equilibre


class Adaptateur(GemseoDiscipline):
    def __init__(self, disc):
        super().__init__(name=type(disc).__name__)
        self.disc = disc
        self.input_grammar.update_from_names(disc.inputs)
        self.output_grammar.update_from_names(disc.outputs)

    def _run(self, input_data):
        y = self.disc.compute({k: input_data[k][0] for k in self.disc.inputs})
        return {k: np.atleast_1d(v) for k, v in y.items()}

    def _compute_jacobian(self, input_names=(), output_names=()):
        self._init_jacobian(input_names, output_names)
        x = {k: self.io.data[k][0] for k in self.disc.inputs}
        for (out, name), value in self.disc.jacobian(x).items():
            if out in self.jac and name in self.jac[out]:
                self.jac[out][name] = np.array([[value]])


def resoudre(minutes, cells, formulation="MDF", hyp=None):
    configure_logger(level="ERROR")
    chain = disciplines(cells, hyp)
    start = equilibre(START["d"], START["cap"], cells, hyp)
    adapted = [Adaptateur(d) for d in chain]
    for disc in adapted:
        disc.io.input_grammar.defaults.update(
            {k: np.array([float(start[k])]) for k in disc.disc.inputs}
        )
    space = DesignSpace()
    for name, (low, up) in BOUNDS.items():
        space.add_variable(name, lower_bound=low, upper_bound=up, value=START[name])
    if formulation == "IDF":
        for name in TARGETS:
            ref = float(start[name])
            space.add_variable(name, lower_bound=0.05 * ref, upper_bound=5 * ref, value=ref)
        settings = IDF_Settings(include_weak_coupling_targets=True)
    else:
        inner = MDAGaussSeidel_Settings(tolerance=1e-11, max_mda_iter=200, warm_start=True)
        settings = MDF_Settings(
            main_mda_settings=MDAChain_Settings(
                inner_mda_settings=inner, tolerance=1e-11, max_mda_iter=200, warm_start=True
            )
        )
    scenario = create_scenario(
        adapted, "m_tot", space, formulation_settings_model=settings
    )
    scenario.add_constraint("endurance", constraint_type="ineq", value=minutes, positive=True)
    scenario.add_constraint("g_current", constraint_type="ineq")
    scenario.add_constraint("g_speed", constraint_type="ineq")
    scenario.execute(
        SLSQP_Settings(
            max_iter=200, ftol_rel=1e-10, ftol_abs=1e-10, xtol_rel=1e-10, xtol_abs=1e-10,
            ineq_tolerance=1e-6, eq_tolerance=1e-6, enable_progress_bar=False,
        )
    )
    res = scenario.optimization_result
    best = space.convert_array_to_dict(res.x_opt)
    return {
        "ok": bool(res.is_feasible),
        "d": float(best["d"][0]),
        "cap": float(best["cap"][0]),
        "m_tot": float(res.f_opt),
        "n_eval": sum(d.n_eval for d in chain),
        "n_jac": sum(d.n_jac for d in chain),
    }
