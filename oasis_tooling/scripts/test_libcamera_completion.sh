#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
# Exercise the pinned methods against synchronous nested queue delivery
set -eo pipefail
source_file=$1/src/libcamera/pipeline/rpi/common/pipeline_base.cpp
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
cat > "$scratch/test.cpp" <<'CPP'
#include <cassert>
#include <queue>
#include <sstream>
#define LOG(a,b) std::ostringstream()
struct Request {
    bool completed = false;
    bool hasPendingBuffers() const { return false; }
    int sequence() const { return 0; }
};
struct CameraData {
    enum class State { Stopped, Error, Busy, Idle, IpaComplete };
    State state_ = State::IpaComplete;
    std::queue<Request*> requestQueue_;
    int invalidFrameCount_ = 0, startupFrameCount_ = 1;
    Request next;
    int started = 0;
    bool stop = false;
    CameraData* pipe() { return this; }
    void handleState();
    void checkRequestCompleted();
    void tryRunPipeline() {
        if (state_ == State::Idle && !requestQueue_.empty()) {
            ++started;
            state_ = State::Busy;
        }
    }
    void completeRequest(Request* request) {
        assert(!request->completed);
        request->completed = true;
        if (stop) {
            state_ = State::Stopped;
            return;
        }
        requestQueue_.push(&next);
        handleState();
    }
};
CPP
sed -n '/^void CameraData::handleState()/,/^}/p; /^void CameraData::checkRequestCompleted()/,/^}/p' "$source_file" >> "$scratch/test.cpp"
cat >> "$scratch/test.cpp" <<'CPP'
int main() {
    for (bool stop : {false, true}) {
        CameraData camera;
        Request first;
        camera.stop = stop;
        camera.requestQueue_.push(&first);
        camera.handleState();
        assert(first.completed && !camera.next.completed);
        if (stop) {
            assert(camera.state_ == CameraData::State::Stopped);
            assert(camera.requestQueue_.empty() && camera.started == 0);
        } else {
            assert(camera.started == 1 && camera.startupFrameCount_ == 0);
            assert(camera.requestQueue_.size() == 1);
            assert(camera.requestQueue_.front() == &camera.next);
        }
    }
}
CPP
c++ -std=c++17 -Wall -Wextra -Werror "$scratch/test.cpp" -o "$scratch/test"
ulimit -c 0
"$scratch/test"
