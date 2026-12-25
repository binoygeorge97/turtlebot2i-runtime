// jpeg_encoder.hpp
//
// A small baseline JPEG encoder, so the camera picture can be sent to the
// viewer in about 30 kB instead of 900 kB. A browser decodes it natively.
//
// What it does, in the order it does it:
//   1. RGB -> Y (brightness), Cb, Cr (colour). The eye sees colour less
//      sharply, so Cb and Cr are kept at half resolution each way ("4:2:0").
//   2. Each 8x8 block of pixels -> 64 frequency amounts (the DCT).
//   3. Each amount is divided by a step size and rounded. Most of the
//      high-frequency ones become zero. This is where the size is saved and
//      the only place detail is lost; `quality` scales the step sizes.
//   4. The surviving numbers are written with short codes for common values
//      (Huffman coding, using the standard tables from the JPEG standard).
//
// No dependencies. Not the fastest encoder there is, but a 640x480 frame
// takes a few milliseconds, and it only runs while a viewer is connected.

#pragma once

#include <cstdint>
#include <vector>

namespace tb::telemetry {

class JpegEncoder {
public:
    // quality: 1 (tiny, blocky) .. 100 (large, near lossless). 70 is a good default.
    explicit JpegEncoder(int quality = 70);

    // Encodes a row-major R,G,B image. `out` is cleared and filled with a
    // complete .jpg file. Its memory is reused from call to call.
    void encode(const std::uint8_t* rgb, int width, int height, std::vector<std::uint8_t>& out);

private:
    struct HuffmanTable {
        std::uint16_t code[256];
        std::uint8_t length[256];
    };

    void put_bits(std::uint32_t bits, int count);
    int encode_block(float* block, const float* divisors, int previous_dc, const HuffmanTable& dc,
                     const HuffmanTable& ac);

    std::uint8_t luma_steps_[64];     // step sizes in file (zig-zag) order
    std::uint8_t chroma_steps_[64];
    float luma_divisors_[64];         // 1 / (step * DCT scale), in block order
    float chroma_divisors_[64];
    HuffmanTable luma_dc_, luma_ac_, chroma_dc_, chroma_ac_;

    std::uint8_t* write_ = nullptr;   // next output byte while encode() runs
    std::uint32_t bit_buffer_ = 0;
    int bit_count_ = 0;
};

}  // namespace tb::telemetry
