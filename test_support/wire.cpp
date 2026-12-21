#include <sys/socket.h>

#include <cassert>
#include <iostream>

#include "simple_message/messages/joint_message.h"
#include "simple_message/messages/joint_traj_pt_message.h"
#include "simple_message/messages/robot_status_message.h"
#include "simple_message/socket/tcp_socket.h"
using namespace industrial;
using namespace industrial::simple_message;
struct Link : tcp_socket::TcpSocket {
  int peer;
  Link() {
    int pair[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, pair) == 0);
    setSockHandle(pair[0]);
    peer = pair[1];
    setConnected(true);
  }
  bool makeConnect() override { return true; }
  ~Link() { close(peer); }
  SimpleMessage roundtrip(SimpleMessage& m) {
    assert(sendMsg(m));
    char b[1024];
    int n = 4 + 12 + m.getData().getBufferSize();
    assert(recv(peer, b, n, MSG_WAITALL) == n);
    std::cout.write(b, n);
    assert(send(peer, b, n, MSG_NOSIGNAL) == n);
    SimpleMessage decoded;
    assert(receiveMsg(decoded, 200));
    return decoded;
  }
};
int main() {
  Link link;
  joint_data::JointData j;
  assert(!j.setJoint(-1, 1) && !j.setJoint(10, 1));
  for (int i = 0; i < 10; i++) assert(j.setJoint(i, (i - 4) * 0.25));
  SimpleMessage m;
  joint_message::JointMessage jm, jd;
  jm.init(1234, j);
  assert(jm.toRequest(m));
  auto a = link.roundtrip(m);
  assert(jd.init(a) && jd.getCommType() == 2 && jd.getSequence() == 1234 &&
         jd.getJoints() == j);
  joint_traj_pt::JointTrajPt p;
  p.init(7, j, 0.125, 2.5);
  joint_traj_pt_message::JointTrajPtMessage tm, td;
  tm.init(p);
  assert(tm.toRequest(m));
  auto b = link.roundtrip(m);
  assert(td.init(b) && td.point_ == p);
  tm.init();
  tm.setSequence(joint_traj_pt::SpecialSeqValues::STOP_TRAJECTORY);
  assert(tm.toRequest(m));
  auto c = link.roundtrip(m);
  assert(td.init(c) && td.point_.getSequence() == -4);
  using namespace robot_status;
  RobotStatus st;
  st.init(TriStates::TS_TRUE, TriStates::TS_FALSE, 37, TriStates::TS_TRUE,
          TriStates::TS_FALSE, RobotModes::AUTO, TriStates::TS_UNKNOWN);
  robot_status_message::RobotStatusMessage sm, sd;
  sm.init(st);
  assert(sm.toTopic(m));
  auto d = link.roundtrip(m);
  assert(sd.init(d) && sd.status_ == st);

  // The socket allows at most 1023 bytes including the 4-byte prefix.
  byte_array::ByteArray payload;
  char bytes[1008] = {};
  assert(payload.load(bytes, 1007));
  assert(m.init(11, 1, 0, payload));
  assert(link.sendMsg(m));
  char frame[1023];
  assert(recv(link.peer, frame, sizeof(frame), MSG_WAITALL) == sizeof(frame));
  assert(send(link.peer, frame, sizeof(frame), MSG_NOSIGNAL) == sizeof(frame));
  assert(link.receiveMsg(m, 100) && m.getMsgLength() == 1019);
  assert(payload.load(bytes, 1));
  assert(m.init(11, 1, 0, payload));
  assert(!link.sendMsg(m) && !link.isConnected());

  Link oversized;
  byte_array::ByteArray prefix;
  assert(prefix.load(1020));
  std::vector<char> raw;
  prefix.copyTo(raw);
  assert(send(oversized.peer, raw.data(), raw.size(), MSG_NOSIGNAL) == 4);
  assert(!oversized.receiveMsg(m, 100) && !oversized.isConnected());

  Link blocked;
  assert(m.init(11, 1, 0));
  const auto start = std::chrono::steady_clock::now();
  while (blocked.sendMsg(m)) {}
  const auto elapsed = std::chrono::steady_clock::now() - start;
  assert(elapsed >= std::chrono::milliseconds(900) && elapsed < std::chrono::seconds(2));
}
