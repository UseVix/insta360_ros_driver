// Let libMediaSDK's real-time stitcher open the hardware decoder for H.264 streams.
//
// The SDK builds the decoder's header data (extradata) from the first keyframe by joining the SPS
// and PPS returned by ins::h264_nalu::retrive_sps_pps(). That function returns them without their
// Annex-B start codes, so the joined data is in no format FFmpeg knows: h264_cuvid refuses to open
// ("Invalid data found when processing input", logged with resolution 0x0) and the SDK decodes on
// the CPU instead. The SDK's H.265 code keeps the start codes and does not have this problem.
//
// The patch makes the function's first instructions jump to a version that keeps the start codes.
// Its only caller in MediaSDK 3.2.0 is the real-time decode thread. It is written only if the whole
// function matches the 3.2.0 code; otherwise nothing changes and the SDK decodes on the CPU.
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
#include <iterator>
#include <string>
#include <vector>

namespace insta360_ros_driver {

  // Same signature and results as ins::h264_nalu::retrive_sps_pps(), but sps and pps start with a
  // start code. Returns 0, or -1 unless the packet begins with an SPS directly followed by a PPS.
  static int retrieve_sps_pps_annexb(const uint8_t* data, unsigned int size,
                                     std::vector<uint8_t>& sps, std::vector<uint8_t>& pps) {
    static constexpr uint8_t kStartCode[] = {0, 0, 0, 1};
    // Offset of the first NAL unit after a start code at or after `from`, 0 if there is none.
    const auto next_nal = [data, size](unsigned int from, unsigned int& start_code_size) -> unsigned int {
      for (unsigned int i = from; i + 4 < size; ++i) {
        if (data[i] != 0 || data[i + 1] != 0) { continue; }
        if (data[i + 2] == 1) { start_code_size = 3; return i + 3; }
        if (data[i + 2] == 0 && data[i + 3] == 1) { start_code_size = 4; return i + 4; }
      }
      return 0;
    };
    if (!data || size <= 4) { return -1; }
    unsigned int code = 0;
    const unsigned int sps_begin = next_nal(0, code);
    if (sps_begin == 0 || sps_begin != code || (data[sps_begin] & 0x1f) != 7) { return -1; }
    const unsigned int pps_begin = next_nal(sps_begin, code);
    if (pps_begin == 0 || (data[pps_begin] & 0x1f) != 8) { return -1; }
    const unsigned int sps_end = pps_begin - code;
    const unsigned int next = next_nal(pps_begin, code);
    const unsigned int pps_end = next != 0 ? next - code : size;

    sps.assign(std::begin(kStartCode), std::end(kStartCode));
    sps.insert(sps.end(), data + sps_begin, data + sps_end);
    pps.assign(std::begin(kStartCode), std::end(kStartCode));
    pps.insert(pps.end(), data + pps_begin, data + pps_end);
    return 0;
  }

  // Returns true if the patch is active (installed now or earlier); on failure `error` says why.
  static bool install_h264_header_patch(std::string& error) {
#if defined(__x86_64__)
    static constexpr const char* kFunction = "_ZN3ins9h264_nalu15retrive_sps_ppsEPKhjRSt6vectorIhSaIhEES6_";
    static constexpr size_t kSize = 543;                           // MediaSDK 3.2.0
    static constexpr uint64_t kFingerprint = 0x07868608fe2eeca0ull;  // FNV-1a of those bytes
    static bool installed = false;
    if (installed) { return true; }

    auto* code = static_cast<uint8_t*>(dlsym(RTLD_DEFAULT, kFunction));
    Dl_info info{};
    void* sym_entry = nullptr;
    if (!code || !dladdr1(code, &info, &sym_entry, RTLD_DL_SYMENT) || !sym_entry ||
        static_cast<const ElfW(Sym)*>(sym_entry)->st_size != kSize) {
      error = "libMediaSDK's SPS/PPS function not found (different SDK build?)";
      return false;
    }
    uint64_t fingerprint = 0xcbf29ce484222325ull;
    for (size_t i = 0; i < kSize; ++i) { fingerprint = (fingerprint ^ code[i]) * 0x100000001b3ull; }
    if (fingerprint != kFingerprint) {
      error = "libMediaSDK's SPS/PPS function differs from MediaSDK 3.2.0; not patching";
      return false;
    }

    uint8_t jump[12] = {0x48, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xe0};  // mov rax, <address>; jmp rax
    const auto target = reinterpret_cast<uint64_t>(&retrieve_sps_pps_annexb);
    std::memcpy(jump + 2, &target, sizeof(target));
    const auto page = static_cast<uintptr_t>(sysconf(_SC_PAGESIZE));
    const auto begin = reinterpret_cast<uintptr_t>(code) & ~(page - 1);
    const auto end = (reinterpret_cast<uintptr_t>(code) + sizeof(jump) + page - 1) & ~(page - 1);
    auto* pages = reinterpret_cast<void*>(begin);
    // Stays executable while writable: other SDK threads may be running code on the same page.
    if (mprotect(pages, end - begin, PROT_READ | PROT_WRITE | PROT_EXEC) != 0) {
      error = std::string("mprotect failed on the function's page: ") + std::strerror(errno);
      return false;
    }
    std::memcpy(code, jump, sizeof(jump));
    mprotect(pages, end - begin, PROT_READ | PROT_EXEC);
    installed = true;
    return true;
#else
    error = "only available on x86-64";
    return false;
#endif
  }

}  // namespace insta360_ros_driver
