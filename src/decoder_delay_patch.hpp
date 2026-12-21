// Set how many decoded frames libMediaSDK's GPU decoder may hold back before handing one out.
//
// MediaSDK decodes on the GPU through FFmpeg's NVIDIA wrapper (h264_cuvid, hevc_cuvid). When it opens
// the decoder, the wrapper tells NVIDIA's parser how many decoded frames it may hold back before
// handing one out (CUVIDPARSERPARAMS::ulMaxDisplayDelay): 4, or 0 with FFmpeg's low-delay flag, which
// MediaSDK does not set. Every frame held back is one frame time of delay (33 ms at 30 fps). The
// camera's stream declares that at most 2 frames may need reordering (num_reorder_frames in its SPS).
//
// The patch replaces that 4 with the requested number, 0 to 4: one byte in the wrapper's init
// function, the 4 in `and ecx, 4`. The function has no symbol of its own, so it is found through the
// exported codec description ff_h264_cuvid_decoder; all NVIDIA wrappers share it. The byte is written
// only if the rest of the function matches the MediaSDK 3.2.0 code; otherwise nothing changes and the
// limit stays 4. Decoding on the CPU is not affected.
// Install before RealTimeStitcher::StartStitch(), so no decode thread is running the function.
// The patch is in memory and process-wide; the library file is not modified.
#pragma once

#ifndef _GNU_SOURCE
#define _GNU_SOURCE  // dladdr1
#endif
#include <dlfcn.h>
#include <link.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>

namespace insta360_ros_driver {

  // MediaSDK's own limit, and the largest one accepted.
  static constexpr int kSdkMaxHeldFrames = 4;

  // Returns true if the GPU decoder now holds back at most `max_held` frames; on failure `error` says why.
  static bool install_decoder_delay_patch(int max_held, std::string& error) {
#if defined(__x86_64__)
    // All of these are for MediaSDK 3.2.0.
    static constexpr size_t kInitSlot = 0x90;      // where the codec description points to its init function
    static constexpr size_t kFunction = 0x7ce0962;  // where that function is in the library
    static constexpr size_t kSize = 3915;
    static constexpr size_t kLimit = 0x9c3;         // the 4 in `and ecx, 4`, which becomes ulMaxDisplayDelay
    static constexpr uint64_t kFingerprint = 0x0edb33a41ae61119ull;  // FNV-1a of the function's bytes, with that 4
    if (max_held < 0 || max_held > kSdkMaxHeldFrames) {
      error = "the number must be from 0 to " + std::to_string(kSdkMaxHeldFrames);
      return false;
    }

    auto* codec = static_cast<uint8_t*>(dlsym(RTLD_DEFAULT, "ff_h264_cuvid_decoder"));
    Dl_info info{};
    void* sym_entry = nullptr;
    uint8_t* code = nullptr;
    if (codec && dladdr1(codec, &info, &sym_entry, RTLD_DL_SYMENT) && sym_entry &&
        static_cast<const ElfW(Sym)*>(sym_entry)->st_size >= kInitSlot + sizeof(code)) {
      std::memcpy(&code, codec + kInitSlot, sizeof(code));
    }
    if (!code || code != static_cast<uint8_t*>(info.dli_fbase) + kFunction) {
      error = "libMediaSDK's GPU decoder setup not found (different SDK build?)";
      return false;
    }
    // The limit byte counts as the original 4, so a function patched before still matches.
    uint64_t fingerprint = 0xcbf29ce484222325ull;
    for (size_t i = 0; i < kSize; ++i) {
      const uint8_t byte = i == kLimit ? static_cast<uint8_t>(kSdkMaxHeldFrames) : code[i];
      fingerprint = (fingerprint ^ byte) * 0x100000001b3ull;
    }
    if (fingerprint != kFingerprint || code[kLimit] > kSdkMaxHeldFrames) {
      error = "libMediaSDK's GPU decoder setup differs from MediaSDK 3.2.0; not patching";
      return false;
    }
    if (code[kLimit] == max_held) {
      return true;
    }

    const auto page = static_cast<uintptr_t>(sysconf(_SC_PAGESIZE));
    auto* page_start = reinterpret_cast<void*>(reinterpret_cast<uintptr_t>(code + kLimit) & ~(page - 1));
    // Stays executable while writable: other SDK threads may be running code on the same page.
    if (mprotect(page_start, page, PROT_READ | PROT_WRITE | PROT_EXEC) != 0) {
      error = std::string("mprotect failed on the function's page: ") + std::strerror(errno);
      return false;
    }
    code[kLimit] = static_cast<uint8_t>(max_held);
    mprotect(page_start, page, PROT_READ | PROT_EXEC);
    return true;
#else
    (void)max_held;
    error = "only available on x86-64";
    return false;
#endif
  }

}  // namespace insta360_ros_driver
