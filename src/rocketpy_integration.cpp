#include "airbrake/deployment_controller.hpp"
#include <pybind11/embed.h>
#include <vector>

namespace py = pybind11;

namespace airbrake{
    static const DeploymentController*
    a_controller = nullptr;
}


PYBIND11_EMBEDDED_MODULE(airbrake_cpp, m)
{

    m.def("compute", [](double tilt_from_vertical_deg, //  starting angle of rocket, in degrees
    double time_s,
    double pressure_pa,
    double altitude_m,
    double temperature_k,
    double vertical_velocity_mps,
    double horizontal_velocity_mps)  )
}