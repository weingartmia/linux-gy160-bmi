#include <pybind11/pybind11.h>
#include "sensorAPI/BMISensor.hpp"
#include "sensorAPI/SettingDefinion.hpp"

namespace py = pybind11;

PYBIND11_MODULE(gy160_bmi,m,py::mod_gil_not_used()){
    class<Setting>
    class<BMISensor>(m,"BMISensor")
        .def("init",BMISensor::init)

}
