"""Print step-response metrics for representative teaching-model settings."""
import csv
import sys
from cstar_b747 import B747Params, response_metrics, run_simulation


def main():
    rows = []
    for command in (-0.2, 0.1, 0.2):
        for omega in (30., 60., 90.):
            metrics = response_metrics(run_simulation(
                B747Params(dnz_step=command, omega0=omega), t_final=12., samples=601
            ))
            rows.append({"command_g": command, "actuator_omega_rad_s": omega, **metrics})
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)


if __name__ == "__main__":
    main()
