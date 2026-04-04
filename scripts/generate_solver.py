#!/usr/bin/env python3

import shutil
from pathlib import Path

from acados_template import AcadosOcpSolver

from quad_x_model import export_quad_x_ocp


def main() -> None:
    package_root = Path(__file__).resolve().parents[1]
    config_path = package_root / "config" / "quad_x.yaml"
    output_dir = package_root / "generated" / "acados_solver"
    output_dir.parent.mkdir(parents=True, exist_ok=True)
    if output_dir.exists():
        shutil.rmtree(output_dir)

    ocp = export_quad_x_ocp(config_path)
    ocp.code_export_directory = str(output_dir)
    json_file = output_dir / "quad_x_nmpc_ocp.json"

    AcadosOcpSolver.generate(
        ocp,
        json_file=str(json_file),
        verbose=True,
    )

    print(f"Generated ACADOS solver code in {output_dir}")


if __name__ == "__main__":
    main()
