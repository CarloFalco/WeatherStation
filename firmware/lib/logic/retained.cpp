#include "retained.h"

#include <string.h>
#include <type_traits>

namespace logic {

static_assert(std::is_trivially_copyable<RetainedData>::value, "RetainedData is copied as bytes");

namespace {
/// Changes when the layout changes, so an old block is discarded after a firmware update.
constexpr uint32_t kMagic =
    0x57530000u ^ (kRetainedVersion << 16) ^ static_cast<uint32_t>(sizeof(RetainedData));
}  // namespace

uint32_t crc32(const void *data, size_t len) {
    const unsigned char *p = static_cast<const unsigned char *>(data);
    uint32_t crc = 0xFFFFFFFFu;
    while (len-- > 0) {
        crc ^= *p++;
        for (int i = 0; i < 8; ++i) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

void saveRetained(RetainedBlock &block, const RetainedData &d) {
    block.magic = 0;  // invalid while being updated
    memcpy(block.data, &d, sizeof(d));
    block.crc = crc32(block.data, sizeof(block.data));
    block.magic = kMagic;
}

bool loadRetained(const RetainedBlock &block, RetainedData &d) {
    if (block.magic != kMagic || block.crc != crc32(block.data, sizeof(block.data))) {
        d = RetainedData{};
        return false;
    }
    memcpy(&d, block.data, sizeof(d));
    return true;
}

uint32_t nextSeq(uint32_t seq) {
    ++seq;
    return seq == 0 ? 1 : seq;
}

}  // namespace logic
