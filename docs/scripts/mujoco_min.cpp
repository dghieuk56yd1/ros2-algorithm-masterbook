// Load an MJCF file, run it and read a sensor or a joint: the whole life cycle of the C API.
// Builds against the headers and library inside the pip wheel, no separate download:
//   MJ=$(python3 -c "import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent)")
//   g++ -std=c++17 -O2 mujoco_min.cpp -I$MJ/include -L$MJ -l:$(basename $MJ/libmujoco.so.*) -Wl,-rpath,$MJ -o mujoco_min
//   ./mujoco_min robot.xml left_wheel_joint 5.0 2.0        # model, joint = actuator name, command, seconds
#include <mujoco/mujoco.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>

struct Deleter {
  void operator()(mjModel* m) const { mj_deleteModel(m); }
  void operator()(mjData* d) const { mj_deleteData(d); }
};

int main(int argc, char** argv) {
  if (argc != 5) return std::fprintf(stderr, "usage: %s model.xml joint command seconds\n", argv[0]), 2;
  char error[1000] = "";
  std::unique_ptr<mjModel, Deleter> m(mj_loadXML(argv[1], nullptr, error, sizeof(error)));
  if (!m) return std::fprintf(stderr, "%s\n", error), 1;
  std::unique_ptr<mjData, Deleter> d(mj_makeData(m.get()));

  const int joint = mj_name2id(m.get(), mjOBJ_JOINT, argv[2]);         // -1 when the name does not exist
  const int act = mj_name2id(m.get(), mjOBJ_ACTUATOR, argv[2]);
  if (joint < 0 || act < 0) return std::fprintf(stderr, "no joint or actuator '%s'\n", argv[2]), 1;
  const int q = m->jnt_qposadr[joint], v = m->jnt_dofadr[joint];       // two different addresses, see 01.1

  const auto t0 = std::chrono::steady_clock::now();
  while (d->time < std::atof(argv[4])) {
    mj_step1(m.get(), d.get());                    // positions, velocities, contacts of THIS instant
    d->ctrl[act] = std::atof(argv[3]);             // a controller goes here: it sees fresh values
    mj_step2(m.get(), d.get());                    // actuators, constraint solver, integration
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("mujoco %d  t %.3f  q %.6f  v %.6f  RTF %.0f\n", mj_version(), d->time, d->qpos[q], d->qvel[v],
              d->time / wall);
  return 0;
}
