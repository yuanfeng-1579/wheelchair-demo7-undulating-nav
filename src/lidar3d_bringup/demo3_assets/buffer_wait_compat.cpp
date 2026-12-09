/*
 * Copyright (c) 2008, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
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

/** \author Wim Meeussen */


#include "tf2_ros/buffer.hpp"

#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

// 只覆盖等待函数；构造、析构、虚表和其余 Buffer 实现继续使用系统库。
namespace tf2_ros
{
TransformStampedFuture
Buffer::waitForTransform(
  const std::string & target_frame, const std::string & source_frame, const tf2::TimePoint & time,
  const tf2::Duration & timeout, TransformReadyCallback callback)
{
  if (nullptr == timer_interface_) {
    throw CreateTimerInterfaceException("timer interface not set before call to waitForTransform");
  }

  auto promise = std::make_shared<std::promise<geometry_msgs::msg::TransformStamped>>();
  TransformStampedFuture future(promise->get_future());

  // Local Humble 0.25.23 compatibility fix for geometry2 issue #992.
  // Never hold the timer-map mutex when registering a BufferCore request.
  // An early TF completion is deferred until the timer mapping exists,
  // instead of making the TF thread wait for registration (AB-BA deadlock).
  struct Registration
  {
    std::mutex mutex;
    bool ready{false};
    bool pending{false};
    tf2::TransformableRequestHandle handle{};
    std::string target;
    std::string source;
    tf2::TimePoint time{};
    tf2::TransformableResult result{tf2::TransformFailure};
  };
  auto registration = std::make_shared<Registration>();
  auto complete = [this, promise, callback, future](
    tf2::TransformableRequestHandle request_handle, const std::string & target_frame,
    const std::string & source_frame, tf2::TimePoint time, tf2::TransformableResult result)
    {
      (void) request_handle;

      bool timeout_occurred = true;
      {
        std::lock_guard<std::mutex> lock(this->timer_to_request_map_mutex_);
        // Check if a timeout already occurred
        for (auto it = timer_to_request_map_.begin(); it != timer_to_request_map_.end(); ++it) {
          if (request_handle == it->second) {
            // The request handle was found, so a timeout has not occurred
            this->timer_interface_->remove(it->first);
            this->timer_to_request_map_.erase(it->first);
            timeout_occurred = false;
            break;
          }
        }
      }

      if (timeout_occurred) {
        return;
      }

      if (result == tf2::TransformAvailable) {
        geometry_msgs::msg::TransformStamped msg_stamped = this->lookupTransform(
          target_frame, source_frame, time);
        promise->set_value(msg_stamped);
      } else {
        promise->set_exception(
          std::make_exception_ptr(
            tf2::LookupException(
              "Failed to transform from " + source_frame + " to " + target_frame)));
      }
      callback(future);
    };

  auto cb = [registration, complete](
    tf2::TransformableRequestHandle handle, const std::string & target,
    const std::string & source, tf2::TimePoint at, tf2::TransformableResult result)
    {
      {
        std::lock_guard<std::mutex> lock(registration->mutex);
        if (!registration->ready) {
          registration->pending = true;
          registration->handle = handle;
          registration->target = target;
          registration->source = source;
          registration->time = at;
          registration->result = result;
          return;
        }
      }
      complete(handle, target, source, at, result);
    };

  bool call_callback = false;
  // BufferCore may invoke cb while holding its own request mutex. Registration
  // must occur without timer_to_request_map_mutex_ held by this thread.
  auto handle = addTransformableRequest(cb, target_frame, source_frame, time);
    future.setHandle(handle);
    if (0 == handle) {
      // Immediately transformable
      geometry_msgs::msg::TransformStamped msg_stamped = lookupTransform(
        target_frame, source_frame, time);
      promise->set_value(msg_stamped);
      call_callback = true;
    } else if (0xffffffffffffffffULL == handle) {
      // Never transformable
      promise->set_exception(
        std::make_exception_ptr(
          tf2::LookupException(
            "Failed to transform from " + source_frame + " to " + target_frame)));
      call_callback = true;
    } else {
      {
        std::lock_guard<std::mutex> lock(timer_to_request_map_mutex_);
        auto timer_handle = timer_interface_->createTimer(
          clock_, timeout,
          std::bind(&Buffer::timerCallback, this, std::placeholders::_1, promise, future, callback));
        timer_to_request_map_[timer_handle] = handle;
      }
      bool pending;
      {
        std::lock_guard<std::mutex> lock(registration->mutex);
        registration->ready = true;
        pending = registration->pending;
      }
      // Run deferred completion outside both registration and timer-map locks.
      if (pending) {
        complete(registration->handle, registration->target, registration->source,
          registration->time, registration->result);
      }
    }
  if (call_callback) {
    callback(future);
  }
  return future;
}

}  // namespace tf2_ros
