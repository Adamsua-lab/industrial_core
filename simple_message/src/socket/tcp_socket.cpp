/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2011, Southwest Research Institute
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 	* Redistributions of source code must retain the above copyright
 * 	notice, this list of conditions and the following disclaimer.
 * 	* Redistributions in binary form must reproduce the above copyright
 * 	notice, this list of conditions and the following disclaimer in the
 * 	documentation and/or other materials provided with the distribution.
 * 	* Neither the name of the Southwest Research Institute, nor the names
 *	of its contributors may be used to endorse or promote products derived
 *	from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#if defined(SIMPLE_MESSAGE_LINUX) && !defined(_WIN32)
#include <poll.h>
#endif
#ifndef FLATHEADERS
#include "simple_message/socket/tcp_socket.h"
#include "simple_message/log_wrapper.h"
#include "simple_message/simple_message.h"
#include "simple_message/shared_types.h"
#else
#include "tcp_socket.h"
#include "log_wrapper.h"
#include "simple_message.h"
#include "shared_types.h"
#endif

using namespace industrial::smpl_msg_connection;
using namespace industrial::byte_array;
using namespace industrial::simple_message;
using namespace industrial::shared_types;

namespace industrial
{
namespace tcp_socket
{

TcpSocket::TcpSocket()
{
}

TcpSocket::~TcpSocket()
// Closes socket
{
  LOG_DEBUG("Destructing TCPSocket");
  CLOSE(this->getSockHandle());
}

int TcpSocket::rawSendBytes(char *buffer, shared_int num_bytes)
{
  int rc = this->SOCKET_FAIL;

#if defined(SIMPLE_MESSAGE_LINUX) && !defined(_WIN32)
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
#endif
  int sent = 0;
  while (sent < num_bytes)
  {
#if defined(SIMPLE_MESSAGE_LINUX) && !defined(_WIN32)
    const int left = remainingMilliseconds(deadline - std::chrono::steady_clock::now());
    if (!left)
    {
      return SOCKET_FAIL;
    }
    rc = SEND(getSockHandle(), buffer + sent, num_bytes - sent, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (rc < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    {
      pollfd event{getSockHandle(), POLLOUT, 0};
      const int ready = poll(&event, 1, left);
      if (ready > 0 || (ready < 0 && errno == EINTR))
      {
        continue;
      }
      return SOCKET_FAIL;
    }
#elif defined(MSG_NOSIGNAL)
    rc = SEND(this->getSockHandle(), buffer + sent, num_bytes - sent, MSG_NOSIGNAL);
#else
    rc = SEND(this->getSockHandle(), buffer + sent, num_bytes - sent, 0);
#endif
    if (rc < 0 && errno == EINTR) continue;
    if (rc <= 0) return SOCKET_FAIL;
    sent += rc;
  }
  rc = sent;
  
  return rc;
}

int TcpSocket::rawReceiveBytes(char *buffer, shared_int num_bytes)
{
  int rc = this->SOCKET_FAIL;
  
  rc = RECV(this->getSockHandle(), buffer, num_bytes, 0);
  
  return rc;
}

bool TcpSocket::rawPoll(int timeout, bool & ready, bool & error)
{
#if defined(SIMPLE_MESSAGE_LINUX) && !defined(_WIN32)
  pollfd event{getSockHandle(), POLLIN, 0};
  const int count = poll(&event, 1, timeout);
  ready = count > 0 && (event.revents & POLLIN);
  error = (count < 0 && errno != EINTR) || (count > 0 && !ready);
  return ready || error;
#else
  timeval time;
  fd_set read, write, except;
  int rc = this->SOCKET_FAIL;
  bool rtn = false;
  ready = false;
  error = false;

  // The select function uses the timeval data structure
  time.tv_sec = timeout / 1000;
  time.tv_usec = (timeout % 1000) * 1000;

  FD_ZERO(&read);
  FD_ZERO(&write);
  FD_ZERO(&except);

  FD_SET(this->getSockHandle(), &read);
  FD_SET(this->getSockHandle(), &except);

  rc = SELECT(this->getSockHandle() + 1, &read, &write, &except, &time);

  if (this->SOCKET_FAIL != rc) {
    if (0 == rc)
      rtn = false;
    else {
      if (FD_ISSET(this->getSockHandle(), &read)) {
        ready = true;
        rtn = true;
      }
      else if(FD_ISSET(this->getSockHandle(), &except)) {
        error = true;
        rtn = true;
      }
      else {
        LOG_WARN("Select returned, but no flags are set");
        rtn = false;
      }
    }
  } else {
    if (errno != EINTR)
    {
      error = true;
      this->logSocketError("Socket select function failed", rc, errno);
    }
    rtn = false;
  }
  return rtn;
#endif
}

} //tcp_socket
} //industrial

