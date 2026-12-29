/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/avfoundation/Capture.hpp"

#include "camera/Authorization.hpp"
#include "camera/CaptureClock.hpp"
#include "camera/avfoundation/Sample.hpp"

#include <chrono>
#include <sstream>
#include <stdexcept>

#import <AVFoundation/AVFoundation.h>
#import <AppKit/NSWorkspace.h>
#import <IOSurface/IOSurface.h>

using namespace OASIS::Camera;
using namespace std::chrono_literals;

@interface OasisVideoDelegate : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate>
{
@public
  std::function<void(CMSampleBufferRef)> sample;
  std::function<void(CMSampleBufferRef)> dropped;
}
@end
@implementation OasisVideoDelegate
- (void)captureOutput:(AVCaptureOutput*)output
    didOutputSampleBuffer:(CMSampleBufferRef)buffer
           fromConnection:(AVCaptureConnection*)connection
{
  sample(buffer);
}
- (void)captureOutput:(AVCaptureOutput*)output
    didDropSampleBuffer:(CMSampleBufferRef)buffer
         fromConnection:(AVCaptureConnection*)connection
{
  dropped(buffer);
}
@end

namespace OASIS::Camera
{
namespace
{
constexpr OSType video = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
constexpr OSType full = kCVPixelFormatType_420YpCbCr8BiPlanarFullRange;
using Steady = std::chrono::steady_clock;

NSString* String(const std::string& s)
{
  return [NSString stringWithUTF8String:s.c_str()];
}

std::string FourCC(OSType code)
{
  return {static_cast<char>(code >> 24), static_cast<char>(code >> 16),
          static_cast<char>(code >> 8), static_cast<char>(code)};
}

NSArray<AVCaptureDevice*>* Devices()
{
#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 140000
  if (@available(macOS 14.0, *))
    return [AVCaptureDeviceDiscoverySession
               discoverySessionWithDeviceTypes:@[
                 AVCaptureDeviceTypeBuiltInWideAngleCamera, AVCaptureDeviceTypeExternal,
                 AVCaptureDeviceTypeContinuityCamera
               ]
                                     mediaType:AVMediaTypeVideo
                                      position:AVCaptureDevicePositionUnspecified]
        .devices;
#endif
  return [AVCaptureDeviceDiscoverySession
             discoverySessionWithDeviceTypes:@[ AVCaptureDeviceTypeBuiltInWideAngleCamera ]
                                   mediaType:AVMediaTypeVideo
                                    position:AVCaptureDevicePositionUnspecified]
      .devices;
}

AVCaptureDevice* Find(const std::string& uid)
{
  for (AVCaptureDevice* device in Devices())
    if (uid.empty() ? [device.deviceType isEqual:AVCaptureDeviceTypeBuiltInWideAngleCamera] &&
                          !device.isContinuityCamera
                    : [device.uniqueID isEqual:String(uid)])
      return device;
  return nil;
}

AVCaptureDeviceFormat* Mode(AVCaptureDevice* device, const CaptureConfig& config)
{
  AVCaptureDeviceFormat* fallback = nil;
  for (AVCaptureDeviceFormat* mode in device.formats)
  {
    const auto size = CMVideoFormatDescriptionGetDimensions(mode.formatDescription);
    if (size.width != config.width || size.height != config.height)
      continue;
    const auto subtype = CMFormatDescriptionGetMediaSubType(mode.formatDescription);
    for (AVFrameRateRange* range in mode.videoSupportedFrameRateRanges)
      if (range.minFrameRate <= config.fps && config.fps <= range.maxFrameRate)
      {
        if (subtype == video || subtype == full)
          return mode;
        if (!fallback)
          fallback = mode;
      }
  }
  return fallback;
}

int64_t Nanoseconds(CMTime time)
{
  // CoreMedia timescale is ticks per second, one billion for nanoseconds
  CMTime ns = CMTimeConvertScale(time, 1'000'000'000, kCMTimeRoundingMethod_Default);
  return CMTIME_IS_NUMERIC(ns) && ns.epoch == 0 ? ns.value : -1;
}

class InputLock
{
public:
  explicit InputLock(AVCaptureDevice* device) : m_device(device)
  {
    NSError* error = nil;
    if (![device lockForConfiguration:&error])
      throw std::runtime_error(error.localizedDescription.UTF8String);
  }
  ~InputLock() { [m_device unlockForConfiguration]; }

private:
  AVCaptureDevice* m_device;
};

// Notifications retain only these flags, including while removal is in flight
struct Events
{
  std::atomic<bool> recover{};
  std::atomic<bool> formatChanged{};
  std::atomic<bool> sleeping{};
  std::atomic<bool> wake{};
};
} // namespace

void ListDevices(std::ostream& out, bool modes, const std::string& uid)
{
  @autoreleasepool
  {
    bool found = false;
    for (AVCaptureDevice* device in Devices())
    {
      if (!uid.empty() && ![device.uniqueID isEqual:String(uid)])
        continue;
      found = true;
      out << device.uniqueID.UTF8String << "  " << device.localizedName.UTF8String << "  "
          << device.deviceType.UTF8String << '\n';
      if (modes)
        for (AVCaptureDeviceFormat* mode in device.formats)
        {
          auto desc = mode.formatDescription;
          auto size = CMVideoFormatDescriptionGetDimensions(desc);
          out << "  " << size.width << "x" << size.height << " "
              << FourCC(CMFormatDescriptionGetMediaSubType(desc));
          for (AVFrameRateRange* range in mode.videoSupportedFrameRateRanges)
            out << "  " << range.minFrameRate << "-" << range.maxFrameRate << " fps";
          out << '\n';
        }
    }
    if (!found)
      throw std::invalid_argument("No matching AVFoundation video device");
  }
}

void PumpCameraEvents()
{
  @autoreleasepool
  {
    // Keep the CLI main run loop available for camera and workspace events
    [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.01]];
  }
}

class Capture::Session
{
public:
  Session(Capture& owner,
          CaptureConfig config,
          std::function<int64_t()> now,
          std::function<void(const std::string&)> report)
    : owner(owner), config(std::move(config)), now(std::move(now)), report(std::move(report))
  {
    auto flags = events;
    NSNotificationCenter* workspace = NSWorkspace.sharedWorkspace.notificationCenter;
    sleepObserver = [workspace addObserverForName:NSWorkspaceWillSleepNotification
                                           object:nil
                                            queue:nil
                                       usingBlock:^(NSNotification*) {
                                         flags->sleeping = true;
                                       }];
    wakeObserver = [workspace addObserverForName:NSWorkspaceDidWakeNotification
                                          object:nil
                                           queue:nil
                                      usingBlock:^(NSNotification*) {
                                        flags->sleeping = false;
                                        flags->wake = true;
                                      }];
  }
  ~Session()
  {
    auto workspace = NSWorkspace.sharedWorkspace.notificationCenter;
    [workspace removeObserver:sleepObserver];
    [workspace removeObserver:wakeObserver];
    Stop();
  }

  void Poll()
  {
    @autoreleasepool
    {
      if (events->sleeping || events->wake.exchange(false))
      {
        if (session)
        {
          Stop();
          report("Suspended capture; reopening selected device after wake");
        }
        return;
      }
      const auto time = Steady::now();
      if (time < next)
        return;
      // Poll session health at 4 Hz. Configuration always runs on this thread
      next = time + 250ms;
      if (!session &&
          !authorization.Ready(
              []
              {
                switch ([AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo])
                {
                  case AVAuthorizationStatusAuthorized:
                    return Permission::Authorized;
                  case AVAuthorizationStatusNotDetermined:
                    return Permission::Undetermined;
                  case AVAuthorizationStatusDenied:
                    return Permission::Denied;
                  default:
                    return Permission::Restricted;
                }
              },
              [this](Authorization::Completion complete)
              {
                report("Waiting for macOS Camera permission");
                [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo
                                         completionHandler:^(BOOL) {
                                           complete();
                                         }];
              }))
        return;

      try
      {
        if (!session)
        {
          @try
          {
            Start();
          }
          @catch (NSException* exception)
          {
            throw std::runtime_error(std::string("AVFoundation configuration: ") +
                                     exception.reason.UTF8String);
          }
          began = lastFrame = Steady::now();
          lastCount = accepted.load();
          return;
        }
        if (owner.trace.enabled && !probing.exchange(true))
        {
          owner.trace.thermal = NSProcessInfo.processInfo.thermalState;
          const auto start = Tick();
          dispatch_async(queue, ^{
            owner.trace.queueNs = Tick() - start;
            probing = false;
          });
        }
        const auto count = accepted.load();
        if (count != lastCount)
        {
          lastFrame = time;
          lastCount = count;
        }
        if (events->formatChanged.exchange(false))
          throw std::runtime_error(
              "Delivered image format or dimensions changed; reselecting mode");
        // Allow startup and brief contention; a 4 s stall triggers recovery
        if (events->recover.exchange(false) || !device.connected || !session.running ||
            time - lastFrame > 4s)
          throw std::runtime_error(
              "Camera disconnected, interrupted, or stopped delivering frames");
        // Replenish retry budget only after sustained healthy delivery
        if (time - began > 30s)
          attempts = 0;
      }
      catch (const std::runtime_error& error)
      {
        Stop();
        // Five retries at 1, 2, 4, 8, 8 seconds, then terminal failure
        if (attempts >= 5)
          throw std::runtime_error("Camera recovery exhausted: " + std::string(error.what()));
        auto delay = 1s * (1 << std::min(attempts++, 3));
        next = time + delay;
        report(std::string(error.what()) + "; retry " + std::to_string(attempts) + " in " +
               std::to_string(delay.count()) + " s");
      }
    }
  }

private:
  void Stop()
  {
    for (id observer in observers)
      [NSNotificationCenter.defaultCenter removeObserver:observer];
    observers = nil;
    [output setSampleBufferDelegate:nil queue:nullptr];
    [session stopRunning];
    // No callback waits on the control thread; drain before clearing state
    dispatch_sync(queue, ^{
                  });
    owner.frames.Flush();
    session = nil;
    output = nil;
    delegate = nil;
    device = nil;
    mapping = {};
    previousClock = nullptr;
    invalidStreak = 0;
    events->recover = false;
    events->formatChanged = false;
  }

  void Start()
  {
    device = Find(selected.empty() ? config.uid : selected);
    if (!device)
    {
      if (selected.empty() && !config.uid.empty())
        throw std::invalid_argument("Unknown AVFoundation device_uid: " + config.uid);
      throw std::runtime_error("Selected camera unavailable: " + selected);
    }
    selected = device.uniqueID.UTF8String;
    AVCaptureDeviceFormat* mode = Mode(device, config);
    if (!mode)
      throw std::invalid_argument(
          "No advertised camera mode at requested dimensions/fps; use --list-modes");
    session = [AVCaptureSession new];
    NSError* error = nil;
    AVCaptureDeviceInput* input = [AVCaptureDeviceInput deviceInputWithDevice:device error:&error];
    if (!input)
      throw std::runtime_error(error.localizedDescription.UTF8String);
    if (![session canAddInput:input])
      throw std::runtime_error("Cannot add camera input");
    [session addInput:input];
    output = [AVCaptureVideoDataOutput new];
    output.alwaysDiscardsLateVideoFrames = YES;
    if (![session canAddOutput:output])
      throw std::runtime_error("Cannot connect video output");
    [session addOutput:output];

    // macOS applies the session preset at startRunning unless the device
    // configuration is still locked when the session starts
    InputLock lock(device);
    [session beginConfiguration];
    @try
    {
      device.activeFormat = mode;
      if (device.activeColorSpace != AVCaptureColorSpace_sRGB &&
          device.activeColorSpace != AVCaptureColorSpace_P3_D65)
      {
        if (![mode.supportedColorSpaces containsObject:@(AVCaptureColorSpace_sRGB)])
          throw std::invalid_argument("Device mode offers no supported SDR color space");
        device.activeColorSpace = AVCaptureColorSpace_sRGB;
      }
      const auto duration = CMTimeMake(1, config.fps);
      device.activeVideoMinFrameDuration = duration;
      device.activeVideoMaxFrameDuration = duration;
    }
    @finally
    {
      [session commitConfiguration];
    }
    const auto native = CMFormatDescriptionGetMediaSubType(mode.formatDescription);
    NSArray* formats = output.availableVideoCVPixelFormatTypes;
    format = 0;
    for (OSType candidate : {native, video, full})
      if ((candidate == video || candidate == full) &&
          (config.pixelFormat == "auto" || config.pixelFormat == FourCC(candidate)) &&
          [formats containsObject:@(candidate)])
      {
        format = candidate;
        break;
      }
    if (!format)
      throw std::invalid_argument("Connected output offers no uncompressed 8-bit NV12");
    output.videoSettings = @{(NSString*)kCVPixelBufferPixelFormatTypeKey : @(format)};
    AVCaptureConnection* connection = [output connectionWithMediaType:AVMediaTypeVideo];
    if (!connection)
      throw std::runtime_error("No video connection");
    if (connection.supportsVideoMirroring)
    {
      connection.automaticallyAdjustsVideoMirroring = NO;
      connection.videoMirrored = NO;
    }
    // Ventura delivers the built-in camera in its native sensor orientation
    bool rotated = false;
#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 140000
    if (@available(macOS 14.0, *))
    {
      if ([connection isVideoRotationAngleSupported:0])
        connection.videoRotationAngle = 0;
      rotated = connection.videoRotationAngle != 0;
    }
#endif
    if (connection.videoMirrored || rotated)
      throw std::invalid_argument("Unable to select unmirrored sensor orientation");

    auto flags = events;
    observers = [NSMutableArray new];
    for (NSString* name in @[
           AVCaptureSessionRuntimeErrorNotification, AVCaptureSessionWasInterruptedNotification,
           AVCaptureDeviceWasDisconnectedNotification
         ])
    {
      id target = [name isEqual:AVCaptureDeviceWasDisconnectedNotification] ? (id)device : session;
      [observers
          addObject:[NSNotificationCenter.defaultCenter addObserverForName:name
                                                                    object:target
                                                                     queue:nil
                                                                usingBlock:^(NSNotification*) {
                                                                  flags->recover = true;
                                                                }]];
    }
    delegate = [OasisVideoDelegate new];
    delegate->dropped = [this](CMSampleBufferRef buffer) { Receive(buffer, true); };
    delegate->sample = [this](CMSampleBufferRef buffer) { Receive(buffer); };
    [output setSampleBufferDelegate:delegate queue:queue];
    [session startRunning];
    if (!session.running)
      throw std::runtime_error("AVCaptureSession failed to start");
    auto active = device.activeFormat.formatDescription;
    const auto activeSize = CMVideoFormatDescriptionGetDimensions(active);
    const double minDuration = CMTimeGetSeconds(device.activeVideoMinFrameDuration);
    const double maxDuration = CMTimeGetSeconds(device.activeVideoMaxFrameDuration);
    // CoreMedia may quantize a reciprocal frame rate to integer nanoseconds
    const double target = 1.0 / config.fps;
    constexpr double toleranceSeconds = 1e-6;
    if (activeSize.width != config.width || activeSize.height != config.height ||
        CMFormatDescriptionGetMediaSubType(active) != native ||
        !(std::abs(minDuration - target) <= toleranceSeconds &&
          std::abs(maxDuration - target) <= toleranceSeconds))
    {
      std::ostringstream error;
      error << "Camera negotiated " << activeSize.width << "x" << activeSize.height << " "
            << FourCC(CMFormatDescriptionGetMediaSubType(active)) << " durations " << minDuration
            << ".." << maxDuration << " s; requested " << config.width << "x" << config.height
            << " at " << config.fps << " fps";
      throw std::runtime_error(error.str());
    }
    std::ostringstream detail;
    detail << device.localizedName.UTF8String << " UID " << selected << " " << config.width << "x"
           << config.height << " " << FourCC(native) << " -> " << FourCC(format)
           << (format == video ? " video" : " full") << " range, requested " << config.fps
           << " fps, rotation 0, unmirrored, transport " << FourCC(device.transportType)
           << " active duration ns " << Nanoseconds(device.activeVideoMinFrameDuration) << ".."
           << Nanoseconds(device.activeVideoMaxFrameDuration) << " exposure mode "
           << static_cast<int>(device.exposureMode);
    report(detail.str());
  }

  void Receive(CMSampleBufferRef buffer, bool dropped = false)
  {
    @autoreleasepool
    {
      SampleTiming row;
      row.entry = Tick();
      auto host = CMClockGetHostTimeClock();
      row.arrival = Nanoseconds(CMClockGetTime(host));
      row.sequence = ++sequence;
      const bool tracing = owner.trace.enabled;
      const auto pts = CMSampleBufferGetPresentationTimeStamp(buffer);
      auto clock = session.synchronizationClock;
      row.converted =
          clock && CMTIME_IS_NUMERIC(pts) ? Nanoseconds(CMSyncConvertTime(pts, clock, host)) : -1;
      if (previousClock != clock)
      {
        owner.frames.Flush();
        mapping = {};
        previousClock = clock;
        previousPts = -1;
        ++generation;
      }
      row.before = Nanoseconds(CMClockGetTime(host));
      row.wall = now();
      row.after = Nanoseconds(CMClockGetTime(host));
      row.generation = generation;
      if (dropped)
      {
        ++owner.stats.dropped;
        auto reason =
            CMGetAttachment(buffer, kCMSampleBufferAttachmentKey_DroppedFrameReason, nullptr);
        row.result = 4;
        if (reason && CFEqual(reason, kCMSampleBufferDroppedFrameReason_FrameWasLate))
        {
          row.result = 1;
          ++owner.stats.late;
        }
        else if (reason && CFEqual(reason, kCMSampleBufferDroppedFrameReason_OutOfBuffers))
        {
          row.result = 2;
          ++owner.stats.buffers;
        }
        else if (reason && CFEqual(reason, kCMSampleBufferDroppedFrameReason_Discontinuity))
        {
          row.result = 3;
          ++owner.stats.discontinuities;
        }
      }
      else
      {
        ++owner.stats.captured;
        Admit(buffer, row);
      }
      if (tracing)
      {
        row.value = pts.value;
        row.scale = pts.timescale;
        row.epoch = pts.epoch;
        row.flags = pts.flags;
        row.duration = Nanoseconds(CMSampleBufferGetDuration(buffer));
        if (auto pixel = CMSampleBufferGetImageBuffer(buffer))
          if (auto surface = CVPixelBufferGetIOSurface(pixel))
            row.surface = IOSurfaceGetID(surface);
        NSDictionary* exif =
            (__bridge NSDictionary*)CMGetAttachment(buffer, CFSTR("{Exif}"), nullptr);
        if ([exif isKindOfClass:NSDictionary.class])
        {
          // Convert EXIF exposure seconds to ns, leave unsupported fields zero
          id seconds = exif[@"ExposureTime"];
          if ([seconds isKindOfClass:NSNumber.class])
            row.exposure = std::llround([seconds doubleValue] * 1e9);
          id ratings = exif[@"ISOSpeedRatings"];
          if ([ratings isKindOfClass:NSArray.class] &&
              [[ratings firstObject] isKindOfClass:NSNumber.class])
            row.iso = [[ratings firstObject] longLongValue];
        }
        row.end = Tick();
        owner.trace.samples.Push(row);
      }
    }
  }

  void Admit(CMSampleBufferRef buffer, SampleTiming& row)
  {
    const auto stamp = mapping.Map(row.converted, row.before, row.wall);
    owner.stats.ageNs = stamp ? row.arrival - row.converted : -1;
    if (mapping.Changed())
    {
      owner.frames.Flush();
      previousPts = -1;
      ++generation;
    }
    if (!stamp)
    {
      row.result = 5;
      ++owner.stats.invalidTime;
      return;
    }
    // Count intervals longer than one and a half requested frame periods
    if (previousPts >= 0 && row.converted - previousPts > 1'500'000'000LL / config.fps)
      ++owner.stats.gaps;
    previousPts = row.converted;
    row.stamp = *stamp;
    try
    {
      const auto pts = CMSampleBufferGetPresentationTimeStamp(buffer);
      const FrameClock clock{row.sequence,
                             generation,
                             row.converted,
                             row.entry,
                             row.arrival,
                             row.before,
                             row.after,
                             row.wall,
                             pts.value,
                             pts.timescale,
                             Nanoseconds(CMSampleBufferGetDuration(buffer))};
      auto frame = RetainFrame(buffer, *stamp, config.width, config.height, format, clock);
      ++accepted;
      invalidStreak = 0;
      row.put = Tick();
      if (auto displaced = owner.frames.Exchange(std::move(frame)))
      {
        row.displaced = displaced->stamp;
        ++owner.stats.replaced;
      }
    }
    catch (const std::exception&)
    {
      if (++invalidStreak >= 3)
        events->formatChanged = true;
      row.result = 6;
      ++owner.stats.invalidFormat;
    }
  }

  std::atomic<bool> probing{};
  int64_t generation{}, sequence{}, previousPts{-1};
  Capture& owner;
  CaptureConfig config;
  std::function<int64_t()> now;
  std::function<void(const std::string&)> report;
  std::string selected;
  Authorization authorization;
  int attempts{};
  Steady::time_point next{}, began{}, lastFrame{};
  uint64_t lastCount{};
  std::atomic<uint64_t> accepted{};
  std::shared_ptr<Events> events = std::make_shared<Events>();
  dispatch_queue_t queue = dispatch_queue_create(
      "org.oasis.camera.samples",
      dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INITIATED, 0));
  AVCaptureSession* session{};
  AVCaptureDevice* device{};
  AVCaptureVideoDataOutput* output{};
  OasisVideoDelegate* delegate{};
  NSMutableArray* observers{};
  id sleepObserver{}, wakeObserver{};
  CaptureClock mapping;
  CMClockRef previousClock{};
  unsigned invalidStreak{};
  OSType format{};
};

Capture::Capture(CaptureConfig config,
                 std::function<int64_t()> now,
                 std::function<void(const std::string&)> status)
  : m_session(
        std::make_unique<Session>(*this, std::move(config), std::move(now), std::move(status)))
{
}
Capture::~Capture()
{
  Stop();
}
void Capture::Stop()
{
  m_session.reset();
  frames.Close();
}
void Capture::Poll()
{
  m_session->Poll();
}
} // namespace OASIS::Camera
