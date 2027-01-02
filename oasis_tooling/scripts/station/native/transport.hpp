// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cerrno>
#include <string_view>

#include <sys/socket.h>
#include <sys/uio.h>

namespace station::transport
{
// Send an opaque observation on the private AF_UNIX SOCK_SEQPACKET endpoint.
// Single attempt only. Count every nonzero errno as loss, including the last
// offer before shutdown. Do not requeue or let a slow consumer stall capture.
[[nodiscard]] inline int send_record(int fd,
                                     std::string_view header,
                                     std::string_view evidence = {},
                                     std::string_view body = {}) noexcept
{
  // Maximum complete observation size in bytes, including the wire header
  constexpr size_t limit = 65536;
  if (header.empty())
    return EINVAL;
  if (header.size() > limit || evidence.size() > limit - header.size() ||
      body.size() > limit - header.size() - evidence.size())
    return EMSGSIZE;

  // sendmsg reads these spans without modifying them
  iovec parts[3]{};
  msghdr message{};
  message.msg_iov = parts;
  for (auto part : {header, evidence, body})
    if (!part.empty())
      parts[message.msg_iovlen++] = {const_cast<char*>(part.data()), part.size()};
  const ssize_t sent = sendmsg(fd, &message, MSG_DONTWAIT | MSG_NOSIGNAL);
  if (sent < 0)
    return errno;
  return static_cast<size_t>(sent) == header.size() + evidence.size() + body.size() ? 0 : EIO;
}
} // namespace station::transport
