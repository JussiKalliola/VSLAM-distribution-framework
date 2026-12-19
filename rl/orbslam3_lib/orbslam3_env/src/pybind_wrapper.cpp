#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include "orbslam3_env/orbslam3_vec_env.h"

namespace py = pybind11;

// Convert a numpy HxWxC uint8 array to cv::Mat without copying.
using ImageArray = py::array_t<uint8_t, py::array::c_style | py::array::forcecast>;

static cv::Mat numpy_to_mat(const ImageArray& arr)
{
    py::buffer_info info = arr.request();
    if ((info.ndim != 2 && info.ndim != 3) ||
        (info.ndim == 3 && info.shape[2] != 1 && info.shape[2] != 3) ||
        info.shape[0] == 0 || info.shape[1] == 0)
        throw py::value_error("image must have shape HxW, HxWx1, or HxWx3");
    int rows = static_cast<int>(info.shape[0]);
    int cols = static_cast<int>(info.shape[1]);
    int chns = (info.ndim == 3) ? static_cast<int>(info.shape[2]) : 1;
    int type  = (chns == 1) ? CV_8UC1 : CV_8UC3;
    return cv::Mat(rows, cols, type, info.ptr);
}

PYBIND11_MODULE(orbslam3_env, m) {
    py::class_<orbslam3::OrbSlam3VecEnv>(m, "ORBSLAM3VecEnv")
        .def(py::init<const std::string&, const std::string&>(),
             py::arg("vocab_path"), py::arg("config_path"))

        // Legacy step — kept for backward compatibility
        .def("step", &orbslam3::OrbSlam3VecEnv::step)

        // Vectorized RL interface (operates on env[0])
        .def("env_step", [](orbslam3::OrbSlam3VecEnv& self,
                             int action,
                             ImageArray img, double timestamp) {
            cv::Mat mat = numpy_to_mat(img);
            self.envStep(action, mat, timestamp);
        })
        .def("get_observation", &orbslam3::OrbSlam3VecEnv::getObservation)
        .def("get_reward",      &orbslam3::OrbSlam3VecEnv::getReward)
        .def("is_done",         &orbslam3::OrbSlam3VecEnv::isDone)
        .def("env_reset",       &orbslam3::OrbSlam3VecEnv::envReset)

        // Per-agent interface — Python VecDistributionEnv calls these for each
        // of the N parallel environments.
        .def("env_step_agent", [](orbslam3::OrbSlam3VecEnv& self,
                                   int agent_id,
                                   int action,
                                   ImageArray img, double timestamp) {
            cv::Mat mat = numpy_to_mat(img);
            self.envStepAgent(agent_id, action, mat, timestamp);
        })
        .def("get_observation_agent", &orbslam3::OrbSlam3VecEnv::getObservationAgent)
        .def("get_handoff_counts_agent", &orbslam3::OrbSlam3VecEnv::getHandoffCountsAgent)
        .def("get_reward_agent",      &orbslam3::OrbSlam3VecEnv::getRewardAgent)
        .def("is_done_agent",         &orbslam3::OrbSlam3VecEnv::isDoneAgent)
        .def("env_reset_agent",       &orbslam3::OrbSlam3VecEnv::envResetAgent);
}
