#include "simple_message/socket/tcp_socket.h"
#include "simple_message/message_handler.h"
#include "simple_message/messages/joint_traj_pt_message.h"
#include "simple_message/messages/joint_message.h"
#include <iostream>
#include <cassert>
#include <thread>
#include <chrono>
#include <sys/socket.h>
using namespace industrial;
using namespace industrial::simple_message;
using namespace std::chrono_literals;
struct Connection: tcp_socket::TcpSocket {
  int peer;
  Connection(){int fd[2];assert(!socketpair(AF_UNIX,SOCK_STREAM,0,fd));setSockHandle(fd[0]);peer=fd[1];setConnected(true);}
  bool makeConnect() override {return true;}
  ~Connection(){close(peer);}
  void writeWords(std::initializer_list<int> data){assert(send(peer,data.begin(),data.size()*sizeof(int),MSG_NOSIGNAL)==static_cast<int>(data.size()*sizeof(int)));}
};
struct Handler: message_handler::MessageHandler {
  Handler(Connection& c){assert(init(10,&c));}
  int count=0;
  bool internalCB(SimpleMessage&) override {++count;return true;}
};
int main(){
 std::cout << std::boolalpha;
 Connection c;
 SimpleMessage req, reply;
 joint_traj_pt_message::JointTrajPtMessage pt;assert(pt.toRequest(req));
 c.writeWords({12,11,CommTypes::SERVICE_REPLY,ReplyTypes::FAILURE});
 bool result = c.sendAndReceiveMsg(req,reply,1000,false);
 assert(result && reply.getReplyCode() == ReplyTypes::FAILURE);
 
 // Delayed confirmation for a point arrives after the original timeout.
 Connection stale;
 SimpleMessage orig;
 bool timed=stale.sendAndReceiveMsg(req,orig,20,false);
 std::cout<<"initial exchange="<<timed<<" connected_after_timeout="<<stale.isConnected()<<"\n";
 stale.writeWords({12,11,3,1});

 joint_traj_pt_message::JointTrajPtMessage stop;stop.setSequence(joint_traj_pt::SpecialSeqValues::STOP_TRAJECTORY);
 SimpleMessage stop_req;assert(stop.toRequest(stop_req));
 SimpleMessage ack;
 bool stop_result=stale.sendAndReceiveMsg(stop_req,ack,40,false);
 assert(!timed && !stale.isConnected() && !stop_result);
 Connection delayed;
 delayed.writeWords({12,11});bool partial=delayed.receiveMsg(reply,20);
 std::cout<<"partial: recv="<<partial<<" stillConnected="<<delayed.isConnected();
 delayed.writeWords({3,1,12,11,3,1});bool next=delayed.receiveMsg(reply,20); assert(!partial && !next && !delayed.isConnected());
 std::cout<<" next_recv="<<next<<" stillConnected="<<delayed.isConnected()<<"\n";
 Connection slow;
 std::thread writer([&](){slow.writeWords({12});std::this_thread::sleep_for(35ms);slow.writeWords({11});std::this_thread::sleep_for(35ms);slow.writeWords({3});std::this_thread::sleep_for(35ms);slow.writeWords({1});});
 auto start=std::chrono::steady_clock::now();bool ok=slow.receiveMsg(reply,60);
 auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-start).count();
 writer.join();assert(!ok && ms < 100);std::cout<<"timeout 60 ms: elapsed="<<ms<<"ms result="<<ok<<"\n";
 SimpleMessage a,b; joint_message::JointMessage joint;assert(joint.toRequest(a));assert(b.init(11,CommTypes::TOPIC,ReplyTypes::INVALID));Handler h(c);
 assert(a.getCommType()==CommTypes::SERVICE_REQUEST);
 assert(h.callback(a) && !h.callback(b) && h.count == 1);
 byte_array::ByteArray wire; a.toByteArray(wire);SimpleMessage reuse;assert(reuse.init(wire));std::cout<<"payload size="<<reuse.getData().getBufferSize();b.toByteArray(wire);assert(reuse.init(wire));std::cout<<" then empty message payload="<<reuse.getData().getBufferSize()<<"\n";assert(reuse.getData().getBufferSize()==0);
}
