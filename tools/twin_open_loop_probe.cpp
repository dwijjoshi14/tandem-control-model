// Open loop probe against TANDEM-SIM's own plant class.
//
// It applies three fixed duty ratios, never a controller, and writes the plant's
// own phase currents and rotor state. This is the baseline the Python reference
// plant is checked against: same inputs, two independent integrations.
//
// Build (from a Tandem-Sim checkout, after cmake has produced libtsim_sim.a):
//   g++ -std=c++20 -O2 -I sim/include tools/twin_open_loop_probe.cpp \
//       build/sim/libtsim_sim.a -o /tmp/twin_probe
// Run:
//   /tmp/twin_probe data/twin_open_loop.csv

#include <cstdio>
#include <cstdlib>

#include "tsim/ideal_plant.h"
#include "tsim/plant_params.h"

int main(int argc, char **argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s OUT.csv\n", argv[0]);
        return 2;
    }

    tsim::PlantParams params = tsim::maxon_ec_i_40_70w_params();
    params.mechanics = tsim::mechanics_params_rigid();

    tsim::IdealPlant plant(params);
    plant.reset(0.0);
    /* The plant defaults to a clamped rotor, which is what the stall probes
     * want. This probe is about a turning shaft. */
    plant.set_rotor_locked(false);

    const int steps = 20000; /* 20 ms at 1 us */
    std::FILE *out = std::fopen(argv[1], "w");
    if (out == nullptr) {
        std::perror("fopen");
        return 1;
    }
    std::fprintf(out,
                 "time_us,duty_a,duty_b,duty_c,ia_a,ib_a,ic_a,"
                 "omega_rad_s,theta_rad\n");

    for (int step = 0; step < steps; ++step) {
        tsim::InverterCommand command{};
        command.bridge_enabled = true;
        /* A voltage vector on the beta axis, so the current is in quadrature
         * with a rotor sitting at zero and the shaft actually turns. A vector
         * on the alpha axis produces no torque at that angle, which is the
         * first thing this probe got wrong. */
        if (step < 10000) {
            command.duty_a = 0.45f;
            command.duty_b = 0.60f;
            command.duty_c = 0.40f;
        } else if (step < 15000) {
            command.duty_a = 0.50f;
            command.duty_b = 0.50f;
            command.duty_c = 0.50f;
        } else {
            command.duty_a = 0.55f;
            command.duty_b = 0.40f;
            command.duty_c = 0.60f;
        }
        /* Logged before the step, so a row is the state at its own timestamp
         * and a replay can apply exactly 250 1 us steps between rows. Logging
         * after the step instead put the first row 1 us in and every comparison
         * 249 microseconds out, which is a 0.45 percent current error that
         * looks like a model difference and is not one. */
        if (step % 250 == 0) {
            const tsim::ElectricalReadout electrical = plant.sample_electrical();
            const tsim::MechanicalState mechanical = plant.mechanical();
            std::fprintf(out, "%d,%.3f,%.3f,%.3f,%.9g,%.9g,%.9g,%.9g,%.9g\n", step,
                         static_cast<double>(command.duty_a), static_cast<double>(command.duty_b),
                         static_cast<double>(command.duty_c), electrical.ia_a, electrical.ib_a,
                         electrical.ic_a, mechanical.omega_rotor_rad_s, mechanical.theta_rotor_rad);
        }
        plant.latch_inverter(command);
        plant.step_one();
    }
    std::fclose(out);
    std::printf("wrote %d rows\n", steps / 250 + 1);
    return 0;
}
