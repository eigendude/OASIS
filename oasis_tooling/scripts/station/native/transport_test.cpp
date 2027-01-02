// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "transport.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>

#include <unistd.h>

using station::transport::send_record;
static void check(bool ok, int line)
{
  if (!ok)
  {
    std::fprintf(stderr, "transport failure at line %d errno %d\n", line, errno);
    std::abort();
  }
}

#define require(test) check((test), __LINE__)
int main(int argc, char** argv)
{
  if (argc == 2)
  {
    const int fd = std::stoi(argv[1]);
    require(send_record(fd, "head", std::string(512, '\0'), "{}") == 0);
    require(send_record(fd, "h", {}, std::string(65535, 'a')) == 0);
    return 0;
  }
  int pair[2];
  require(socketpair(AF_UNIX, SOCK_SEQPACKET, 0, pair) == 0);
  require(send_record(pair[1], "") == EINVAL);
  require(send_record(pair[1], std::string(65537, 'x')) == EMSGSIZE);
  require(send_record(pair[1], "header", std::string(65536, 'x')) == EMSGSIZE);
  require(send_record(pair[1], "h", "a", std::string(65535, 'x')) == EMSGSIZE);
  int result = 0;
  int queued = 0;
  const std::string payload(512, 'z');
  while ((result = send_record(pair[1], payload)) == 0)
    ++queued;
  require(queued > 0 && (result == EAGAIN || result == EWOULDBLOCK));
  for (int i = 0; i < queued; ++i)
  {
    char bytes[513];
    require(recv(pair[0], bytes, sizeof(bytes), MSG_DONTWAIT) == 512);
    require(std::string_view(bytes, 512) == payload);
  }
  require(send_record(pair[1], "after") == 0);
  close(pair[0]);
  result = send_record(pair[1], "lost");
  require(result == ECONNRESET || result == EPIPE);
  close(pair[1]);
}
