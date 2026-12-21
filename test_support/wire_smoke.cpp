#include "simple_message/simple_message.h"
#include "simple_message/socket/simple_socket.h"
#include "simple_message/smpl_msg_connection.h"
#include <cassert>
#include <cstring>
#include <iostream>
using namespace industrial;
class Socket : public simple_socket::SimpleSocket {
public:
  Socket(){setConnected(true);}
  bool makeConnect() override {return true;}
  int rawSendBytes(char*,shared_types::shared_int n) override {return n-1;}
  int rawReceiveBytes(char*,shared_types::shared_int) override {assert(false);return -1;}
  bool rawPoll(int,bool&,bool&) override {assert(false);return false;}
  using SimpleSocket::sendBytes;
  using SimpleSocket::receiveBytes;
};
int main(){
 byte_array::ByteArray data, wire;
 shared_types::shared_int value=0x01020304, back=0;
 assert(data.load(value)); std::vector<char> bytes; data.copyTo(bytes);
#ifdef BYTE_SWAPPING
 assert(static_cast<unsigned char>(bytes[0])==1);
#else
 assert(static_cast<unsigned char>(bytes[0])==4);
#endif
 assert(data.unload(back)); assert(back==value);
 simple_message::SimpleMessage msg, decoded;
 assert(msg.init(1,simple_message::CommTypes::TOPIC,simple_message::ReplyTypes::INVALID));
 msg.toByteArray(wire); assert(wire.getBufferSize()==12); assert(decoded.init(wire));
 assert(decoded.getMessageType()==1);
 Socket s; byte_array::ByteArray b; b.load(value);
 assert(!s.sendBytes(b)); assert(!s.isConnected()); s.makeConnect();
 Socket fresh; assert(!fresh.receiveBytes(b,1025,1));assert(!fresh.receiveBytes(b,-1,1));
 Socket zero; assert(zero.receiveBytes(b,0,1));
 std::cout << "wire layout, roundtrip, short send, receive bounds: PASS\n";
}
