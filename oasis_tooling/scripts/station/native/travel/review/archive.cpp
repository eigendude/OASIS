// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "../travel.hpp"

#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace station;

// Replay only. Record holes in the raw archive. Never infer camera drops
// from subsampled files or supply a registration the archive cannot prove.
int main(int argc, char** argv)
{
  if (argc < 2)
    return 2;
  auto image = std::make_unique<Image>();
  std::cout << "file,frames,adjacent,observed,motions\n";
  for (int i = 1; i < argc; ++i)
  {
    std::ifstream stream(argv[i], std::ios::binary);
    if (!stream)
      throw std::runtime_error("Cannot open exposure archive");
    Exposure previous{};
    int frames = 0, adjacent = 0, observed = 0, emitted = 0;
    travel::Channel channel;
    while (stream.read(reinterpret_cast<char*>(image.get()), sizeof(Image)))
    {
      const auto& e = image->e;
      if (e.version != 1 || e.generation <= 0 || e.cols != width || e.rows != height ||
          e.format != int(Format::Bt601Full) || e.sensor_ns <= 0 || e.header_ns <= 0)
        throw std::runtime_error("Unexpected native image");
      if (frames && e.generation == previous.generation && e.ordinal - previous.ordinal == 1 &&
          e.sequence - previous.sequence == 1)
        ++adjacent;
      previous = e;
      Observation panel{};
      if (!station_detect(image->pixels.data(), bytes, Format(e.format), &panel))
        throw std::runtime_error("Detector unavailable");
      observed += panel.reason == Reason::Observed;
      std::optional<travel::Motion> motion;
      if (!channel.offer(*image, panel, 0) || !channel.poll(motion))
        throw std::runtime_error("Offline transfer failure");
      emitted += motion.has_value();
      ++frames;
    }
    if (!frames || !stream.eof() || stream.gcount() || emitted)
      throw std::runtime_error("Incomplete archive or unbound motion");
    std::cout << argv[i] << ',' << frames << ',' << adjacent << ',' << observed << ',' << emitted
              << '\n';
  }
}
