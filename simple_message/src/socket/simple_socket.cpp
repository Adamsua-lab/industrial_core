#include <algorithm>
#include <chrono>
/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2011, Yaskawa America, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *       * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *       * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *       * Neither the name of the Yaskawa America, Inc., nor the names
 *       of its contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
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

#ifndef FLATHEADERS
#include "simple_message/socket/simple_socket.h"
#include "simple_message/log_wrapper.h"
#else
#include "simple_socket.h"
#include "log_wrapper.h"
#endif

using namespace industrial::byte_array;
using namespace industrial::shared_types;

namespace industrial
{
  namespace simple_socket
  {

    bool SimpleSocket::sendBytes(ByteArray & buffer)
    {
      int rc = this->SOCKET_FAIL;
      bool rtn = false;

      if (this->isConnected())
      {
        // Nothing restricts the ByteArray from being larger than the what the socket
        // can handle.
        if (this->MAX_BUFFER_SIZE > (int)buffer.getBufferSize())
        {

          // copy to local array, since ByteArray no longer supports
          // direct pointer-access to data values
          std::vector<char> localBuffer;
          buffer.copyTo(localBuffer);
          rc = localBuffer.empty() ? 0 : rawSendBytes(localBuffer.data(), localBuffer.size());
          if (rc == static_cast<int>(localBuffer.size()))
          {
            rtn = true;
          }
          else
          {
            rtn = false;
            logSocketError("Socket sendBytes failed", rc, errno);
          }

        }
        else
        {
          LOG_ERROR("Buffer size: %u, is greater than max socket size: %u", buffer.getBufferSize(), this->MAX_BUFFER_SIZE);
          rtn = false;
        }

      }
      else
      {
        rtn = false;
        LOG_WARN("Not connected, bytes not sent");
      }

      if (!rtn)
      {
        this->setConnected(false);
      }

      return rtn;

    }

    bool SimpleSocket::receiveBytes(ByteArray & buffer, shared_int num_bytes, shared_int timeout_ms)
    {
      if (num_bytes < 0 || num_bytes > MAX_BUFFER_SIZE) { invalidate(); return false; }
      buffer.init();
      if (!isConnected()) return false;
      if (!num_bytes) return true;
      const auto deadline = std::min(frame_deadline_, std::chrono::steady_clock::now() +
          std::chrono::milliseconds(std::max(0, timeout_ms)));
      int remaining = num_bytes;
      while (remaining > 0)
      {
#if defined(SIMPLE_MESSAGE_USE_ROS) || defined(ROS)
        if (!rclcpp::ok()) { invalidate(); return false; }
#endif
        int wait = timeout_ms == 0 ? 0 : SOCKET_POLL_TO;
        if (timeout_ms > 0)
        {
          auto left = smpl_msg_connection::remainingMilliseconds(deadline - std::chrono::steady_clock::now());
          if (left == 0)
          {
            // A raw idle poll consumes nothing. receiveMsg invalidates any failed frame.
            if (remaining != num_bytes)
            {
              invalidate();
            }
            return false;
          }
          wait = std::min<int>(wait, left);
        }
        bool ready = false, error = false;
        if (!rawPoll(wait, ready, error) && !error && timeout_ms != 0)
        {
          continue;
        }
        if (error || !ready)
        {
          if (error || remaining != num_bytes)
          {
            invalidate();
          }
          return false;
        }
        int count = rawReceiveBytes(buffer_, remaining);
        if (count < 0 && errno == EINTR) continue;
        if (count <= 0 || count > remaining || !buffer.load(buffer_, count)) { invalidate(); return false; }
        remaining -= count;
      }
      return true;
    }

  }  //simple_socket
}  //industrial
