// Let libMediaSDK's GPU decoder hold back at most 2 decoded frames instead of 4.
//
// MediaSDK decodes on the GPU through FFmpeg's NVIDIA wrapper (h264_cuvid, hevc_cuvid). When it opens
// the decoder, the wrapper tells NVIDIA's parser how many decoded frames it may hold back before
// handing one out (CUVIDPARSERPARAMS::ulMaxDisplayDelay): 4, or 0 with FFmpeg's low-delay flag, which
// MediaSDK does not set. Every frame held back is one frame time of delay (33 ms at 30 fps). The
// camera's stream declares that at most 2 frames may need reordering (num_reorder_frames in its SPS).
//
// The patch changes that 4 to a 2: one byte in the wrapper's init function. The function has no
// symbol of its own, so it is found through the exported codec description ff_h264_cuvid_decoder; all
// NVIDIA wrappers share it. The byte is written only if the whole function matches the MediaSDK 3.2.0
// code; otherwise nothing changes and the limit stays 4.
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

  // Returns true if the patch is active (installed now or earlier); on failure `error` says why.
  static bool install_decoder_delay_patch(std::string& error) {
#if defined(__x86_64__)
    static constexpr uint8_t kMaxFramesHeld = 2;
    // All of these are for MediaSDK 3.2.0.
    static constexpr size_t kInitSlot = 0x90;      // where the codec description points to its init function
    static constexpr size_t kFunction = 0x7ce0962;  // where that function is in the library
    static constexpr size_t kSize = 3915;
    static constexpr size_t kLimit = 0x9c3;         // the 4 in `and ecx, 4`, which becomes ulMaxDisplayDelay
    static constexpr uint64_t kFingerprint = 0x0edb33a41ae61119ull;  // FNV-1a of the function's bytes
    static bool installed = false;
    if (installed) { return true; }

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
    uint64_t fingerprint = 0xcbf29ce484222325ull;
    for (size_t i = 0; i < kSize; ++i) { fingerprint = (fingerprint ^ code[i]) * 0x100000001b3ull; }
    if (fingerprint != kFingerprint) {
      error = "libMediaSDK's GPU decoder setup differs from MediaSDK 3.2.0; not patching";
      return false;
    }

    const auto page = static_cast<uintptr_t>(sysconf(_SC_PAGESIZE));
    auto* page_start = reinterpret_cast<void*>(reinterpret_cast<uintptr_t>(code + kLimit) & ~(page - 1));
    // Stays executable while writable: other SDK threads may be running code on the same page.
    if (mprotect(page_start, page, PROT_READ | PROT_WRITE | PROT_EXEC) != 0) {
      error = std::string("mprotect failed on the function's page: ") + std::strerror(errno);
      return false;
    }
    code[kLimit] = kMaxFramesHeld;
    mprotect(page_start, page, PROT_READ | PROT_EXEC);
    installed = true;
    return true;
#else
    error = "only available on x86-64";
    return false;
#endif
  }

}  // namespace insta360_ros_driver
