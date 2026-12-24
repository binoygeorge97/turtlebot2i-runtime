#include "telemetry/jpeg_encoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace tb::telemetry {

namespace {

// Where each coefficient of an 8x8 block goes in the file: low frequencies
// first, zig-zagging towards the high ones.
constexpr std::uint8_t kZigZag[64] = {
    0,  1,  5,  6,  14, 15, 27, 28, 2,  4,  7,  13, 16, 26, 29, 42, 3,  8,  12, 17, 25, 30,
    41, 43, 9,  11, 18, 24, 31, 40, 44, 53, 10, 19, 23, 32, 39, 45, 52, 54, 20, 22, 33, 38,
    46, 51, 55, 60, 21, 34, 37, 47, 50, 56, 59, 61, 35, 36, 48, 49, 57, 58, 62, 63};

// Step sizes at quality 50, from Annex K of the JPEG standard.
constexpr int kLumaSteps[64] = {
    16, 11, 10, 16, 24,  40,  51,  61,  12, 12, 14, 19, 26,  58,  60,  55,
    14, 13, 16, 24, 40,  57,  69,  56,  14, 17, 22, 29, 51,  87,  80,  62,
    18, 22, 37, 56, 68,  109, 103, 77,  24, 35, 55, 64, 81,  104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99};
constexpr int kChromaSteps[64] = {
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99};

// The standard Huffman tables (Annex K again): how many codes there are of
// each length 1..16, then the values in order of increasing code.
constexpr std::uint8_t kDcLumaCounts[16] = {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0};
constexpr std::uint8_t kDcChromaCounts[16] = {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
constexpr std::uint8_t kDcValues[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
constexpr std::uint8_t kAcLumaCounts[16] = {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d};
constexpr std::uint8_t kAcLumaValues[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa};
constexpr std::uint8_t kAcChromaCounts[16] = {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77};
constexpr std::uint8_t kAcChromaValues[162] = {
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa};

// Huffman codes are not stored in the file, only the counts and values above;
// the codes follow from them: count upwards, shifting left at each new length.
template <typename Table>
void build_codes(const std::uint8_t* counts, const std::uint8_t* values, Table& table) {
    std::memset(&table, 0, sizeof(table));
    std::uint16_t code = 0;
    int index = 0;
    for (int length = 1; length <= 16; ++length) {
        for (int k = 0; k < counts[length - 1]; ++k) {
            table.code[values[index]] = code++;
            table.length[values[index]] = static_cast<std::uint8_t>(length);
            ++index;
        }
        code = static_cast<std::uint16_t>(code << 1);
    }
}

// The 8-point DCT of Arai, Agui and Nakajima: 5 multiplications instead of
// 64. Its outputs come out scaled by fixed factors, which the divisor tables
// undo for free. `p` points at 8 values `stride` apart.
void dct_8(float* p, int stride) {
    float& d0 = p[0];
    float& d1 = p[stride];
    float& d2 = p[2 * stride];
    float& d3 = p[3 * stride];
    float& d4 = p[4 * stride];
    float& d5 = p[5 * stride];
    float& d6 = p[6 * stride];
    float& d7 = p[7 * stride];

    const float s07 = d0 + d7, m07 = d0 - d7;
    const float s16 = d1 + d6, m16 = d1 - d6;
    const float s25 = d2 + d5, m25 = d2 - d5;
    const float s34 = d3 + d4, m34 = d3 - d4;

    // Even half
    const float e0 = s07 + s34, e3 = s07 - s34;
    const float e1 = s16 + s25, e2 = s16 - s25;
    d0 = e0 + e1;
    d4 = e0 - e1;
    const float z1 = (e2 + e3) * 0.707106781F;
    d2 = e3 + z1;
    d6 = e3 - z1;

    // Odd half
    const float o0 = m34 + m25, o1 = m25 + m16, o2 = m16 + m07;
    const float z5 = (o0 - o2) * 0.382683433F;
    const float z2 = o0 * 0.541196100F + z5;
    const float z4 = o2 * 1.306562965F + z5;
    const float z3 = o1 * 0.707106781F;
    const float z11 = m07 + z3, z13 = m07 - z3;
    d5 = z13 + z2;
    d3 = z13 - z2;
    d1 = z11 + z4;
    d7 = z11 - z4;
}

void put_u16(std::vector<std::uint8_t>& out, int value) {
    out.push_back(static_cast<std::uint8_t>(value >> 8));
    out.push_back(static_cast<std::uint8_t>(value & 0xFF));
}

void put_huffman_segment(std::vector<std::uint8_t>& out, int table_id, const std::uint8_t* counts,
                         const std::uint8_t* values, int value_count) {
    out.push_back(0xFF);
    out.push_back(0xC4);
    put_u16(out, 2 + 1 + 16 + value_count);
    out.push_back(static_cast<std::uint8_t>(table_id));
    out.insert(out.end(), counts, counts + 16);
    out.insert(out.end(), values, values + value_count);
}

// A number is written as a size class (how many bits it needs) followed by
// that many bits. Negative numbers use the bit pattern of (value - 1).
void size_and_bits(int value, int& size, std::uint32_t& bits) {
    const int magnitude = value < 0 ? -value : value;
    size = 0;
    while ((magnitude >> size) != 0) ++size;
    const int raw = value < 0 ? value - 1 : value;
    bits = static_cast<std::uint32_t>(raw) & ((1U << size) - 1U);
}

}  // namespace

JpegEncoder::JpegEncoder(int quality) {
    quality = std::clamp(quality, 1, 100);
    const int scale = quality < 50 ? 5000 / quality : 200 - quality * 2;
    // Scale factors of dct_8's outputs, times sqrt(8) each so that row * column gives 8.
    static constexpr float kDctScale[8] = {
        1.0F * 2.828427125F,         1.387039845F * 2.828427125F, 1.306562965F * 2.828427125F,
        1.175875602F * 2.828427125F, 1.0F * 2.828427125F,         0.785694958F * 2.828427125F,
        0.541196100F * 2.828427125F, 0.275899379F * 2.828427125F};
    for (int i = 0; i < 64; ++i) {
        const int luma = std::clamp((kLumaSteps[i] * scale + 50) / 100, 1, 255);
        const int chroma = std::clamp((kChromaSteps[i] * scale + 50) / 100, 1, 255);
        luma_steps_[kZigZag[i]] = static_cast<std::uint8_t>(luma);
        chroma_steps_[kZigZag[i]] = static_cast<std::uint8_t>(chroma);
        const float dct_scale = kDctScale[i / 8] * kDctScale[i % 8];
        luma_divisors_[i] = 1.0F / (static_cast<float>(luma) * dct_scale);
        chroma_divisors_[i] = 1.0F / (static_cast<float>(chroma) * dct_scale);
    }
    build_codes(kDcLumaCounts, kDcValues, luma_dc_);
    build_codes(kAcLumaCounts, kAcLumaValues, luma_ac_);
    build_codes(kDcChromaCounts, kDcValues, chroma_dc_);
    build_codes(kAcChromaCounts, kAcChromaValues, chroma_ac_);
}

void JpegEncoder::put_bits(std::uint32_t bits, int count) {
    bit_count_ += count;
    bit_buffer_ |= bits << (24 - bit_count_);
    while (bit_count_ >= 8) {
        const auto byte = static_cast<std::uint8_t>((bit_buffer_ >> 16) & 0xFF);
        *write_++ = byte;
        if (byte == 0xFF) *write_++ = 0;   // 0xFF inside the data must be followed by 0
        bit_buffer_ <<= 8;
        bit_count_ -= 8;
    }
}

int JpegEncoder::encode_block(float* block, const float* divisors, int previous_dc,
                              const HuffmanTable& dc, const HuffmanTable& ac) {
    for (int row = 0; row < 8; ++row) dct_8(block + row * 8, 1);
    for (int column = 0; column < 8; ++column) dct_8(block + column, 8);

    int quantized[64];
    for (int i = 0; i < 64; ++i) {
        const float v = block[i] * divisors[i];
        quantized[kZigZag[i]] = static_cast<int>(v < 0.0F ? v - 0.5F : v + 0.5F);
    }

    // The first number (the block's average) is sent as a difference from the
    // previous block's, because neighbouring blocks are usually alike.
    int size = 0;
    std::uint32_t bits = 0;
    size_and_bits(quantized[0] - previous_dc, size, bits);
    put_bits(dc.code[size], dc.length[size]);
    if (size > 0) put_bits(bits, size);

    // The other 63: "skip this many zeros, then this value".
    int last = 63;
    while (last > 0 && quantized[last] == 0) --last;
    int zeros = 0;
    for (int i = 1; i <= last; ++i) {
        if (quantized[i] == 0) {
            ++zeros;
            continue;
        }
        while (zeros >= 16) {   // "16 zeros" has a code of its own
            put_bits(ac.code[0xF0], ac.length[0xF0]);
            zeros -= 16;
        }
        size_and_bits(quantized[i], size, bits);
        const int symbol = (zeros << 4) | size;
        put_bits(ac.code[symbol], ac.length[symbol]);
        put_bits(bits, size);
        zeros = 0;
    }
    if (last != 63) put_bits(ac.code[0x00], ac.length[0x00]);   // "the rest is zero"
    return quantized[0];
}

void JpegEncoder::encode(const std::uint8_t* rgb, int width, int height,
                         std::vector<std::uint8_t>& out) {
    out.clear();
    bit_buffer_ = 0;
    bit_count_ = 0;

    // ---- File header ----
    static constexpr std::uint8_t kStart[] = {0xFF, 0xD8, 0xFF, 0xE0, 0, 16, 'J', 'F', 'I', 'F',
                                              0,    1,    1,    0,    0, 1,  0,   1,   0,   0};
    out.insert(out.end(), kStart, kStart + sizeof(kStart));
    out.push_back(0xFF);   // the two step-size tables
    out.push_back(0xDB);
    put_u16(out, 2 + 65 + 65);
    out.push_back(0);
    out.insert(out.end(), luma_steps_, luma_steps_ + 64);
    out.push_back(1);
    out.insert(out.end(), chroma_steps_, chroma_steps_ + 64);
    out.push_back(0xFF);   // image size and the three channels
    out.push_back(0xC0);
    put_u16(out, 17);
    out.push_back(8);
    put_u16(out, height);
    put_u16(out, width);
    static constexpr std::uint8_t kChannels[] = {3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1};
    out.insert(out.end(), kChannels, kChannels + sizeof(kChannels));
    put_huffman_segment(out, 0x00, kDcLumaCounts, kDcValues, 12);
    put_huffman_segment(out, 0x10, kAcLumaCounts, kAcLumaValues, 162);
    put_huffman_segment(out, 0x01, kDcChromaCounts, kDcValues, 12);
    put_huffman_segment(out, 0x11, kAcChromaCounts, kAcChromaValues, 162);
    static constexpr std::uint8_t kScan[] = {0xFF, 0xDA, 0, 12, 3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0};
    out.insert(out.end(), kScan, kScan + sizeof(kScan));

    // ---- Picture data: 16x16 pixels at a time ----
    // The data is written through a plain pointer into room set aside up
    // front. Even at quality 100 a block cannot need more than 2 bytes per
    // number plus stuffing, so 4 bytes per pixel sample is always enough.
    const std::size_t header_size = out.size();
    out.resize(header_size + static_cast<std::size_t>(width + 16) * (height + 16) * 6 + 16);
    write_ = out.data() + header_size;

    int dc_y = 0, dc_cb = 0, dc_cr = 0;
    float y[4][64];
    float cb[64];
    float cr[64];
    std::uint8_t edge[16 * 16 * 3];   // a copy of the 16x16 square when it hangs over the edge
    for (int top = 0; top < height; top += 16) {
        for (int left = 0; left < width; left += 16) {
            const std::uint8_t* square = rgb + (static_cast<std::ptrdiff_t>(top) * width + left) * 3;
            std::ptrdiff_t stride = static_cast<std::ptrdiff_t>(width) * 3;
            if (top + 16 > height || left + 16 > width) {   // repeat the last row / column
                for (int row = 0; row < 16; ++row) {
                    const int source_row = std::min(top + row, height - 1);
                    for (int column = 0; column < 16; ++column) {
                        const int source_column = std::min(left + column, width - 1);
                        std::memcpy(edge + (row * 16 + column) * 3,
                                    rgb + (static_cast<std::ptrdiff_t>(source_row) * width + source_column) * 3, 3);
                    }
                }
                square = edge;
                stride = 16 * 3;
            }
            for (int row = 0; row < 16; ++row) {
                const std::uint8_t* pixel = square + row * stride;
                float* y_left = y[(row / 8) * 2] + (row % 8) * 8;
                float* y_right = y[(row / 8) * 2 + 1] + (row % 8) * 8;
                float* cb_row = cb + (row / 2) * 8;
                float* cr_row = cr + (row / 2) * 8;
                if (row % 2 == 0) {
                    for (int k = 0; k < 8; ++k) cb_row[k] = cr_row[k] = 0.0F;
                }
                for (int column = 0; column < 16; ++column, pixel += 3) {
                    const float r = pixel[0], g = pixel[1], b = pixel[2];
                    (column < 8 ? y_left[column] : y_right[column - 8]) =
                        0.299F * r + 0.587F * g + 0.114F * b - 128.0F;
                    cb_row[column / 2] += (-0.168736F * r - 0.331264F * g + 0.5F * b) * 0.25F;
                    cr_row[column / 2] += (0.5F * r - 0.418688F * g - 0.081312F * b) * 0.25F;
                }
            }
            for (auto& block : y) {
                dc_y = encode_block(block, luma_divisors_, dc_y, luma_dc_, luma_ac_);
            }
            dc_cb = encode_block(cb, chroma_divisors_, dc_cb, chroma_dc_, chroma_ac_);
            dc_cr = encode_block(cr, chroma_divisors_, dc_cr, chroma_dc_, chroma_ac_);
        }
    }
    put_bits(0x7F, 7);   // pad the last byte with ones
    *write_++ = 0xFF;
    *write_++ = 0xD9;
    out.resize(static_cast<std::size_t>(write_ - out.data()));
    write_ = nullptr;
}

}  // namespace tb::telemetry
