// D2-B controller stand-in (offline, no robot): the release's real ZMQ input path driven by a
// 50 Hz loop that copies the control loop's streamed-motion frame step
// (g1_deploy_onnx_ref.cpp 3411-3437). Not in it: policy, encoder, motors, real planner.
//
// - ZMQManager with the stock arguments (no reference guard, no guarded planner): its command,
//   planner and pose subscribers, mode switches and StreamedMotionMerger are the release's code.
// - A fake planner thread stands in for the planner: when the manager enables it, the current
//   motion becomes a one-frame "planner_motion" (what planner_reference_active reports as 1).
// - Each tick: the frame step for streamed motion (hold `reserve` frames before the buffer's
//   end, as the encoder's future-frame observations need), then a g1_debug feedback message
//   {index, planner_reference_active, played_q, body_q_target} on --feedback-port, and one log line:
//   <monotonic s> <flag> <motion name> <frame> <timesteps> <held> <29 joint values>
//
// - Built with -DHARNESS_BUILD against the 222 handover deploy's source (native e182107) it
//   constructs ZMQManager as that deploy does (--harness-planner-hold 1|0). Changes of the
//   operator start/stop flags (stop = the deploy's control loop ends: SONIC off) go to stderr.
// - With --obs-endpoint (physics, D2-C): each tick also PUSHes what the encoder reads to a
//   physics process (physics_peer.py): flag, play, frame, timesteps, held, reinit heading,
//   motion (a streamed motion with joints, not standby or the planner), then
//   the 10 future frames at step 5 (clamped to the last frame, as the control loop gathers them):
//   joint positions [10x29], joint velocities [10x29] (Isaac order), body quaternions [10x4].
//   627 little-endian doubles. With --feedback-port 0 the stand-in publishes no feedback (the
//   physics process does, with the simulated robot's joints).
//
//   controller_standin --port 5556 --feedback-port 5557 --reserve 46 --log out.log
//                      [--obs-endpoint tcp://127.0.0.1:5560]
#include "input_interface/zmq_manager.hpp"
#include "policy_parameters.hpp"  // isaaclab_to_mujoco: body_q_target in the deploy's order

#include <nlohmann/json.hpp>
#include <zmq.h>

#include <csignal>
#include <cstdio>
#include <ctime>

static volatile std::sig_atomic_t g_stop = 0;
// SIGUSR1 (test): the pose input fails while commands and feedback go on; body_q_target keeps
// the last followed frame, as the deploy keeps its temporary reference.
volatile std::sig_atomic_t g_pose_frozen = 0;

static double mono() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char** argv) {
  int port = 5556, feedback_port = 5557, reserve = 46;
  bool harness_hold = false;
  std::string log_path = "standin.log", obs_endpoint;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string k = argv[i];
    if (k == "--port") port = std::stoi(argv[i + 1]);
    else if (k == "--feedback-port") feedback_port = std::stoi(argv[i + 1]);
    else if (k == "--reserve") reserve = std::stoi(argv[i + 1]);
    else if (k == "--log") log_path = argv[i + 1];
    else if (k == "--obs-endpoint") obs_endpoint = argv[i + 1];
    else if (k == "--harness-planner-hold") harness_hold = std::string(argv[i + 1]) == "1";
  }
  std::signal(SIGTERM, [](int) { g_stop = 1; });
  std::signal(SIGINT, [](int) { g_stop = 1; });
  std::signal(SIGUSR1, [](int) { g_pose_frozen = 1; });
  std::vector<double> target(29);

#ifdef HARNESS_BUILD  // the 222 handover deploy (native e182107): --harness-planner-hold
  ZMQManager manager("127.0.0.1", port, "pose", "command", "planner", false, false,
                     Vr3PtSafetyFilter::Config{}, harness_hold, true);
#else
  ZMQManager manager("127.0.0.1", port);  // stock: reference_timeout_ms 0, no guarded planner
#endif

  auto standby = std::make_shared<MotionSequence>();
  standby->name = "standby";
  standby->ReserveCapacity(1, 29, 1, 1, 0, 0);
  standby->timesteps = 1;
  auto planner_motion = std::make_shared<MotionSequence>();
  planner_motion->name = "planner_motion";
  planner_motion->ReserveCapacity(1, 29, 1, 1, 0, 0);
  planner_motion->timesteps = 1;

  MotionDataReader reader;
  std::shared_ptr<const MotionSequence> current = standby;
  int frame = 0;
  OperatorState op;
  bool reinit = false, report_temperature = false;
  DataBuffer<HeadingState> heading;
  heading.SetData(HeadingState());
  PlannerState planner_state;
  DataBuffer<MovementState> movement;
  movement.SetData(MovementState());
  std::mutex motion_mutex;

  std::thread planner([&] {  // the planner's first inference, as far as the manager can tell
    while (!g_stop) {
      if (planner_state.enabled && !planner_state.initialized) {
        std::lock_guard<std::mutex> lock(motion_mutex);
        current = planner_motion;
        frame = 0;
        planner_state.initialized = true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  void* ctx = zmq_ctx_new();
  void* pub = zmq_socket(ctx, ZMQ_PUB);
  int linger = 0;
  zmq_setsockopt(pub, ZMQ_LINGER, &linger, sizeof(linger));
  std::string endpoint = "tcp://127.0.0.1:" + std::to_string(feedback_port);
  if (feedback_port != 0 && zmq_bind(pub, endpoint.c_str()) != 0) {
    std::perror("feedback bind");
    return 2;
  }
  void* obs = nullptr;
  if (!obs_endpoint.empty()) {
    obs = zmq_socket(ctx, ZMQ_PUSH);
    zmq_setsockopt(obs, ZMQ_LINGER, &linger, sizeof(linger));
    if (zmq_connect(obs, obs_endpoint.c_str()) != 0) {
      std::perror("obs connect");
      return 2;
    }
  }
  FILE* log = std::fopen(log_path.c_str(), "w");
  if (log == nullptr) {
    std::perror("log");
    return 2;
  }

  long index = 0;
  bool reported_stop = false, reported_start = false;
  double next = mono();
  while (!g_stop) {
    manager.update();
    manager.handle_input(reader, current, frame, op, reinit, heading, true, planner_state,
                         movement, motion_mutex, report_temperature);
    if (op.stop != reported_stop || op.start != reported_start) {  // the deploy would act on these
      std::fprintf(stderr, "%.6f operator start=%d stop=%d\n", mono(), int(op.start), int(op.stop));
      reported_stop = op.stop;
      reported_start = op.start;
    }
    std::vector<double> q(29, 0.0);
    std::vector<double> packet_obs(627, 0.0);
    int flag = 0, held = 0, steps = 0, at = 0;
    std::string name;
    {
      std::lock_guard<std::mutex> lock(motion_mutex);
      // The control loop's frame step for non-planner motion (copied).
      bool use_planner_motion = current && current == planner_motion;
      if (!use_planner_motion && current && current->timesteps > 0 && op.play) {
        frame++;
        if (current->name == "streamed" && frame >= current->timesteps - reserve) {
          frame = frame - 1;
          held = 1;
        }
      }
      flag = use_planner_motion ? 1 : 0;
      name = current ? current->name : "none";
      steps = current ? current->timesteps : 0;
      at = steps > 0 ? std::min(std::max(frame, 0), steps - 1) : 0;
      if (steps > 0 && current->GetNumJoints() == 29) {
        const double* jp = current->JointPositions(at);
        q.assign(jp, jp + 29);
      }
      if (obs != nullptr) {  // the encoder's gather (GatherMotion*MultiFrame, 10 frames, step 5)
        bool motion = !use_planner_motion && current != standby && steps > 0 &&
                      current->GetNumJoints() == 29 && current->GetNumBodyQuaternions() > 0;
        double head[7] = {double(flag), double(op.play), double(frame), double(steps),
                          double(held), double(reinit), double(motion)};
        std::copy(head, head + 7, packet_obs.begin());
        reinit = false;  // the control loop's UpdateHeadingState consumes it
        for (int i = 0; motion && i < 10; ++i) {
          int f = frame + (op.play ? i * 5 : 0);
          f = std::min(std::max(f, 0), steps - 1);
          const double* jp = current->JointPositions(f);
          const double* jv = current->JointVelocities(f);
          const auto& bq = current->BodyQuaternions(f)[0];
          std::copy(jp, jp + 29, packet_obs.begin() + 7 + i * 29);
          std::copy(jv, jv + 29, packet_obs.begin() + 297 + i * 29);
          std::copy(bq.begin(), bq.end(), packet_obs.begin() + 587 + i * 4);
        }
      }
    }
    if (obs != nullptr) zmq_send(obs, packet_obs.data(), packet_obs.size() * 8, ZMQ_DONTWAIT);
    nlohmann::json msg = {
        {"index", index++}, {"planner_reference_active", {flag}}, {"played_q", q}};
    if (q.size() == 29) {  // as the deploy's output map: the followed frame, MuJoCo (motor) order
      if (!g_pose_frozen)
        for (int i = 0; i < 29; ++i) target[i] = q[isaaclab_to_mujoco[i]];
      msg["body_q_target"] = target;
    }
    std::vector<std::uint8_t> body = nlohmann::json::to_msgpack(msg);
    std::string packet = "g1_debug";
    packet.append(body.begin(), body.end());
    if (feedback_port != 0) zmq_send(pub, packet.data(), packet.size(), ZMQ_DONTWAIT);
    std::fprintf(log, "%.6f %d %s %d %d %d", mono(), flag, name.c_str(), frame, steps, held);
    for (double v : q) std::fprintf(log, " %.6f", v);
    std::fprintf(log, "\n");
    std::fflush(log);
    next += 0.02;
    double now = mono();
    if (next < now) next = now + 0.02;
    std::this_thread::sleep_for(std::chrono::duration<double>(next - now));
  }
  g_stop = 1;
  planner.join();
  std::fclose(log);
  zmq_close(pub);
  if (obs != nullptr) zmq_close(obs);
  zmq_ctx_term(ctx);
  return 0;
}
