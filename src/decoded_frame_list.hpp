// Access to the decoded frames that wait inside libMediaSDK's real-time stitcher.
//
// RealTimeStitcher::HandleVideoData() lets one decoded frame through per packet. Frames that are
// decoded and not yet let through wait in a list in ins::RealTimeStream, without any limit. The SDK
// offers no way to see or shorten that list, so this reads it directly and removes frames with the
// exported ins::RealTimeStream::RemoveMediaSample().
//
// The offsets are those of MediaSDK 3.2.0. attach() compares the whole SDK function that uses them
// with the 3.2.0 code and refuses any other build, in which case nothing is read or removed.
// Nothing in the SDK's code is changed.
#pragma once

#ifndef _GNU_SOURCE
#define _GNU_SOURCE  // dladdr1
#endif
#include <dlfcn.h>
#include <link.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

namespace insta360_ros_driver {

  class DecodedFrameList {
  public:
    // `stitcher` is an ins::RealTimeStitcher, which holds only a pointer to its implementation.
    // Returns false if this is not MediaSDK 3.2.0; `error` then says so.
    bool attach(void* stitcher, std::string& error) {
      static constexpr const char* kFunction = "_ZN3ins19RealTimeStitcherImp15HandleVideoDataEPKhmlhi";
      static constexpr size_t kSize = 4399;
      static constexpr uint64_t kFingerprint = 0x6902a7a3fb24fff2ull;  // FNV-1a of those bytes
      const auto* code = static_cast<const uint8_t*>(dlsym(RTLD_DEFAULT, kFunction));
      const auto remove = reinterpret_cast<RemoveFunction>(
        dlsym(RTLD_DEFAULT, "_ZN3ins14RealTimeStream17RemoveMediaSampleEl"));
      Dl_info info{};
      void* sym_entry = nullptr;
      if (!stitcher || !code || !remove || !dladdr1(code, &info, &sym_entry, RTLD_DL_SYMENT) || !sym_entry ||
          static_cast<const ElfW(Sym)*>(sym_entry)->st_size != kSize) {
        error = "libMediaSDK's packet function not found (different SDK build?)";
        return false;
      }
      uint64_t fingerprint = 0xcbf29ce484222325ull;
      for (size_t i = 0; i < kSize; ++i) { fingerprint = (fingerprint ^ code[i]) * 0x100000001b3ull; }
      if (fingerprint != kFingerprint) {
        error = "libMediaSDK's packet function differs from MediaSDK 3.2.0";
        return false;
      }
      stitcher_ = stitcher;
      remove_ = remove;
      return true;
    }

    bool attached() const { return remove_ != nullptr; }

    // Number of decoded frames waiting.
    size_t waiting() const {
      char* stream = this->stream();
      if (!stream) { return 0; }
      std::lock_guard<std::mutex> lock(mutex(stream));
      return static_cast<size_t>(field<Frame*>(stream, kEnd) - field<Frame*>(stream, kBegin));
    }

    // Removes the `count` oldest waiting frames, or all of them if fewer are waiting. Exactly `count`
    // when called on the thread that calls HandleVideoData(), the only call that takes frames out;
    // the decoder only adds newer ones meanwhile.
    void remove_oldest(size_t count) {
      char* stream = this->stream();
      if (!stream) { return; }
      int64_t last = 0;
      {
        std::lock_guard<std::mutex> lock(mutex(stream));
        const Frame* begin = field<Frame*>(stream, kBegin);
        count = std::min(count, static_cast<size_t>(field<Frame*>(stream, kEnd) - begin));
        if (count == 0) { return; }
        last = begin[count - 1].timestamp;
      }
      remove_(stream, last);  // removes every frame up to this timestamp; takes the lock itself
    }

  private:
    using RemoveFunction = void (*)(void* stream, long timestamp);
    struct Frame {
      int64_t timestamp;
      void* sample[2];  // std::shared_ptr<ins::MediaSample>
    };
    static constexpr size_t kStream = 0x3e8;  // in RealTimeStitcherImp: the (first) RealTimeStream
    static constexpr size_t kBegin = 0x18;    // in RealTimeStream: std::vector<Frame> begin and end
    static constexpr size_t kEnd = 0x20;
    static constexpr size_t kMutex = 0x68;    // in RealTimeStream: guards that vector

    template <typename T> static T& field(char* object, size_t offset) { return *reinterpret_cast<T*>(object + offset); }
    static std::mutex& mutex(char* stream) { return field<std::mutex>(stream, kMutex); }
    char* stream() const { return attached() ? field<char*>(*static_cast<char**>(stitcher_), kStream) : nullptr; }

    void* stitcher_ = nullptr;
    RemoveFunction remove_ = nullptr;
  };

}  // namespace insta360_ros_driver
