// 用 C++14 以上编译器在编译期验证固件使用的边沿解码函数。
#include "hipnuc_edges.h"

constexpr bool check_stream(unsigned percent)
{
    hipnuc_decoder_t decoder = {};
    uint8_t byte = 0;
    unsigned received = 0;
    bool high = true;
    for (unsigned value = 0; value < 256; ++value)
    {
        unsigned word = (value << 1) | 0x200U;
        for (unsigned i = 0; i < 10; ++i)
        {
            bool level = (word >> i) & 1U;
            if (level == high) continue;
            high = level;
            // 从计数器回绕前开始，连续发送全部 256 个字节。
            uint16_t stamp = 65530U + (10ULL * value + i) * HIPNUC_CAPTURE_HZ
                                      * 100U / (HIPNUC_BAUD_RATE * percent);
            int result = hipnuc_edge(&decoder, stamp, &byte);
            if (result < 0 || (result && byte != received++)) return false;
        }
    }
    return received == 255 && hipnuc_finish(&decoder, &byte) == 1 && byte == 255;
}
static_assert(check_stream(100), "8N1");
static_assert(check_stream(98), "slow");
static_assert(check_stream(102), "fast");
