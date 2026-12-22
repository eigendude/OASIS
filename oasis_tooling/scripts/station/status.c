/*
 * Copyright (C) 2026 Garrett Brown
 * This file is part of OASIS - https://github.com/eigendude/OASIS
 * SPDX-License-Identifier: Apache-2.0
 */
// Read one owner reply without loading ROS or creating a filesystem socket.
// Keep status.py for maintenance checks that interpret the result.
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

static int inspect(const char* root)
{
  struct sockaddr_un address = {.sun_family = AF_UNIX};
  const int length = snprintf(address.sun_path, sizeof(address.sun_path), "%s/control.sock", root);
  if (length < 0 || (size_t)length >= sizeof(address.sun_path))
    return EXIT_FAILURE;

  // Linux autobinds an abstract return address with just the family.
  // Connect to the private service so only its replies reach this socket.
  const int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
  const struct timeval timeout = {.tv_sec = 1};
  if (fd < 0 || setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) ||
      setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) ||
      bind(fd, (struct sockaddr*)&address, offsetof(struct sockaddr_un, sun_path)) ||
      connect(fd, (struct sockaddr*)&address, sizeof(address)))
  {
    perror("Station status socket");
    return EXIT_FAILURE;
  }

  static const char request[] = "{\"action\":\"status\"}";
  if (send(fd, request, sizeof(request) - 1, 0) != sizeof(request) - 1)
  {
    perror("Station status request");
    return EXIT_FAILURE;
  }
  // Match the client protocol ceiling. MSG_TRUNC returns the original length.
  char reply[65536];
  const ssize_t size = recv(fd, reply, sizeof(reply), MSG_TRUNC);
  close(fd);
  if (size <= 0 || (size_t)size > sizeof(reply))
  {
    fputs("Missing or oversized Station reply\n", stderr);
    return EXIT_FAILURE;
  }
  if (fwrite(reply, 1, size, stdout) != (size_t)size || putchar('\n') == EOF || fflush(stdout))
    return EXIT_FAILURE;
  return EXIT_SUCCESS;
}

int main(int argc, char** argv)
{
  return argc == 2 ? inspect(argv[1]) : EXIT_FAILURE;
}
