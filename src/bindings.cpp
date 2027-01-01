#include <pybind11/pybind11.h>
#include "sensorAPI/BMISensor.hpp"
#include "sensorAPI/SettingDefinion.hpp"

namespace py = pybind11;



PYBIND11_MODULE(gy160_bmi,m,py::mod_gil_not_used()){
    class<Setting>
    class<BMISensor>(m,"BMISensor")
        .def(py::init<Setting setting>())
        .def("init",BMISensor::init)
        .def("enable_no_motion_event", BMISensor::enableNoMotionEvent, py::arg("Route"))
        .def("enable_any_motion_event",BMISensor::enableAnyMotionEvent, py::arg("Route"))
        .def("enable_sig_motion_event",BMISensor::enableSigMotionEvent, py::arg("Route"))
        .def("enable_flat_event",BMISensor::enableFlatEvent, py::arg("Route"))
        .def("enable_orient_event",BMISensor::enableOrientEvent, py::arg("Route"))
        .def("enable_low_g_event",BMISensor::enableLowGEvent, py::arg("Route"))
        .def("enable_high_g_event",BMISensor::enableHighGEvent, py::arg("Route"))
        .def("enable_step_detect_event",BMISensor::enableStepDetectEvent, py::arg("Route"))


}
