"""Formulations MDF et IDF dans OpenMDAO."""

import openmdao.api as om

from .modele import BOUNDS, COUPLINGS, START, disciplines, equilibre


class Composant(om.ExplicitComponent):
    def initialize(self):
        self.options.declare("disc", recordable=False)

    def setup(self):
        disc = self.options["disc"]
        for name in disc.inputs:
            self.add_input(name, 1.0)
        for name in disc.outputs:
            self.add_output(name, 1.0)
        self.declare_partials("*", "*")

    def compute(self, inputs, outputs):
        disc = self.options["disc"]
        for name, value in disc.compute({k: inputs[k][0] for k in disc.inputs}).items():
            outputs[name] = value

    def compute_partials(self, inputs, partials):
        disc = self.options["disc"]
        for key, value in disc.jacobian({k: inputs[k][0] for k in disc.inputs}).items():
            partials[key] = value


def resoudre(minutes, cells, formulation="MDF", hyp=None):
    chain = disciplines(cells, hyp)
    prob = om.Problem(reports=False)
    model = prob.model
    start = equilibre(START["d"], START["cap"], cells, hyp)
    for name in BOUNDS:
        model.set_input_defaults(name, START[name])
        model.add_design_var(name, *BOUNDS[name], ref0=BOUNDS[name][0], ref=BOUNDS[name][1])
    for disc in chain:
        idf = formulation == "IDF"
        rename_in = [(k, f"{k}_t") if idf and k in TARGETS else k for k in disc.inputs]
        model.add_subsystem(
            type(disc).__name__.lower(),
            Composant(disc=disc),
            promotes_inputs=rename_in,
            promotes_outputs=disc.outputs,
        )
    if formulation == "MDF":
        # Gauss-Seidel comme dans GEMSEO, puis dérivées couplées par solveur direct.
        model.nonlinear_solver = om.NonlinearBlockGS(
            maxiter=200, atol=1e-11, rtol=1e-11, iprint=-1, err_on_non_converge=True
        )
        model.linear_solver = om.DirectSolver()
    else:
        for name in TARGETS:
            ref = float(start[name])
            model.set_input_defaults(f"{name}_t", ref)
            model.add_design_var(f"{name}_t", lower=0.05 * ref, upper=5 * ref, ref=ref)
            eq = om.ExecComp(f"r_{name} = ({name} - {name}_t) / {ref}")
            model.add_subsystem(f"eq_{name}", eq, promotes=["*"])
            model.add_constraint(f"r_{name}", equals=0.0)
    model.add_objective("m_tot")
    model.add_constraint("endurance", lower=minutes, ref=minutes)
    model.add_constraint("g_current", upper=0.0)
    model.add_constraint("g_speed", upper=0.0)
    prob.driver = om.ScipyOptimizeDriver(optimizer="SLSQP", tol=1e-10, maxiter=200, disp=False)
    prob.setup()
    result = prob.run_driver()
    return {
        "ok": bool(result.success),
        "d": float(prob.get_val("d")[0]),
        "cap": float(prob.get_val("cap")[0]),
        "m_tot": float(prob.get_val("m_tot")[0]),
        "n_eval": sum(d.n_eval for d in chain),
        "n_jac": sum(d.n_jac for d in chain),
    }


# Variables échangées entre disciplines, dédoublées par la formulation IDF.
TARGETS = (*COUPLINGS, "p_hover", "p_max", "w_req")
